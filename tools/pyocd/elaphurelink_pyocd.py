#!/usr/bin/env python3
"""pyOCD transport interface for the Wi-Fi DAPLink board (elaphureLink).

The board (YD-ESP32S3 / KSDIY ESP32S3 running wireless-esp8266-dap +
MicroLink) joins the tailnet itself and advertises mDNS on LAN
(dap-<mac6>.local), so the probe is reachable at its tailnet address,
LAN IP, or .local mDNS hostname.

Protocol: elaphureLink handshake, then vendor async scope where every
CMSIS-DAP command is length-prefixed both ways:

  request:  [0x88, 0x01, len_hi, len_lo, <cmsis-dap command...>]
  response: [0x88, status, len_hi, len_lo, <cmsis-dap response...>]

Vendor commands supported:
  0x01  EL_NATIVE_PASSTHROUGH  raw CMSIS-DAP command passthrough
  0x02  EL_SCOPE_ENTER         enter length-prefixed async scope
  0x03  EL_SCOPE_EXIT          exit async scope
  0x04  EL_LED_PHASE           set RGB LED / LCD flashing phase
  0x05  EL_RESET_HALT          atomic ESP32-side SWD reset + VC_CORERESET halt

Environment:
  DAPLINK_HOST   board address (default 100.100.67.5)
  DAPLINK_PORT   board port (default 3240)
  DAPLINK_TUNNEL_PROXY=1
                 connect through an HTTP CONNECT tunnel proxy instead of
                 directly (used from the Muse VM, where tailnet access
                 goes through a runtime proxy; proxy URL from HTTPS_PROXY,
                 port replaced with 3130)
"""
import base64
import ipaddress
import os
import socket
import struct
import time
from urllib.parse import urlparse

from pyocd.probe.pydapaccess.interface.interface import Interface

EL_LINK_IDENTIFIER = 0x8A656C70
EL_VENDOR_PREFIX = 0x88
EL_NATIVE_PASSTHROUGH = 0x01
EL_SCOPE_ENTER = 0x02
EL_SCOPE_EXIT = 0x03
EL_LED_PHASE = 0x04
EL_RESET_HALT = 0x05

# Flags for EL_RESET_HALT
RESET_HALT_CATCH_RESET = 0x01
RESET_HALT_FORCE_PIN = 0x02

# LED phases for set_led_phase() (board firmware >= LED status feature)
LED_IDLE = 0
LED_ERASE = 1
LED_PROGRAM = 2
LED_VERIFY = 3

DEFAULT_HOST = os.environ.get("DAPLINK_HOST", "100.100.67.5")
DEFAULT_PORT = int(os.environ.get("DAPLINK_PORT", "3240"))

# Per-process caches: avoid paying ~1s Windows mDNS lookup on every
# socket open and avoid retrying EL_RESET_HALT on older board firmware.
_HOST_IP_CACHE = {}
_RESET_HALT_UNSUPPORTED = set()


def resolve_host(host, retries=10, retry_delay=1.0):
    """Resolve a hostname (including .local mDNS) to an IPv4 address once.

    IP literals and tunnel-proxy targets are returned unchanged.
    For .local mDNS names, retries up to `retries` times (default 10) with
    `retry_delay` seconds (default 1.0s) between attempts.
    """
    if not host or os.environ.get("DAPLINK_TUNNEL_PROXY") == "1":
        return host
    try:
        ipaddress.ip_address(host)
        return host
    except ValueError:
        pass
    cached = _HOST_IP_CACHE.get(host)
    if cached:
        return cached
    is_mdns = host.rstrip(".").lower().endswith(".local")
    max_attempts = max(1, int(retries)) if is_mdns else 1
    last_exc = None
    for attempt in range(1, max_attempts + 1):
        if is_mdns and attempt == 1:
            print(f"[mdns] resolving {host}...", flush=True)
        try:
            infos = socket.getaddrinfo(host, None, socket.AF_INET,
                                       socket.SOCK_STREAM)
            ip = infos[0][4][0]
            _HOST_IP_CACHE[host] = ip
            return ip
        except OSError as exc:
            last_exc = exc
            if attempt < max_attempts:
                print(f"[mdns] resolve {host} failed "
                      f"(attempt {attempt}/{max_attempts}: {exc}); "
                      f"retrying in {retry_delay:g}s...", flush=True)
                time.sleep(retry_delay)
    raise last_exc


def clear_host_cache(host=None):
    if host is None:
        _HOST_IP_CACHE.clear()
    else:
        _HOST_IP_CACHE.pop(host, None)


def _connect_direct(host, port, timeout):
    target = resolve_host(host)
    return socket.create_connection((target, port), timeout=timeout)


def _connect_via_tunnel(host, port, timeout):
    proxy = os.environ.get("HTTPS_PROXY") or os.environ.get("https_proxy")
    if not proxy:
        raise RuntimeError("HTTPS_PROXY not set; cannot reach tailnet")
    u = urlparse(proxy)
    sock = socket.create_connection((u.hostname, 3130), timeout=timeout)
    sock.settimeout(timeout)
    req = f"CONNECT {host}:{port} HTTP/1.1\r\nHost: {host}:{port}\r\n"
    if u.username:
        cred = base64.b64encode(
            f"{u.username}:{u.password or ''}".encode()
        ).decode()
        req += f"Proxy-Authorization: Basic {cred}\r\n"
    req += "\r\n"
    sock.sendall(req.encode())
    data = b""
    while b"\r\n\r\n" not in data:
        chunk = sock.recv(4096)
        if not chunk:
            raise ConnectionError("proxy closed during CONNECT")
        data += chunk
        if len(data) > 65536:
            raise ConnectionError("proxy response too large")
    head, _, rest = data.partition(b"\r\n\r\n")
    status = head.split(b"\r\n", 1)[0].decode(errors="replace")
    if " 200" not in status:
        raise ConnectionError(f"CONNECT failed: {status}")
    if rest:
        raise ConnectionError(f"unexpected {len(rest)} bytes after CONNECT")
    return sock


def install_probe_before_dormant_swj():
    """Patch pyOCD SWJSequenceSender to probe DPIDR before dormant activation.

    On ADIv6 targets (e.g. M5531), sending dormant activation to an
    already-awake DP knocks it back into dormant state, causing
    No-ACK / No-cores-discovered failures between consecutive flashes.
    On ADIv5 targets (e.g. M251), dormant activation must never be sent.

    With this patch:
      - Always send plain SWD line reset + 0xE79E + line reset + idle first.
      - If use_dormant is False (ADIv5): done immediately.
      - If use_dormant is True (ADIv6/auto): read DPIDR first; only send
        jtag_to_dormant + dormant_to_swd when DPIDR fails (DP truly dormant).
    """
    from pyocd.probe.swj import SWJSequenceSender

    if getattr(SWJSequenceSender, "_probe_before_dormant_patched", False):
        return

    def _switch_to_swd(self):
        self.line_reset()
        self._probe.swj_sequence(16, 0xE79E)
        self.line_reset()
        self._probe.swj_sequence(8, 0x00)
        if not self._use_dormant:
            return
        try:
            self._probe.read_dp(0)
            return
        except Exception:
            pass
        self.line_reset()
        self.jtag_to_dormant()
        self.dormant_to_swd()

    SWJSequenceSender.switch_to_swd = _switch_to_swd
    SWJSequenceSender._probe_before_dormant_patched = True


def install_clean_debug_sequences():
    """Make pyOCD power up the DP directly instead of pack DebugPortStart.

    Nuvoton.NuMicroM55_DFP's DebugPortStart asserts nRESET for 8 ms and then
    waits 72.8 ms (DAP_Delay(72800)) before returning -- plenty of time for a
    previous power-down/MPU/lockup image to run and kill SWD. Its
    DebugPortStop also clears C_DEBUGEN and powers down the DP on close.

    Returning False for DebugPortStart lets pyOCD's DebugPort.power_up_debug()
    handle DP power-up cleanly with no blind 72.8 ms free-run window.
    Must be paired with session option:
      "pack.debug_sequences.disabled_sequences": ["DebugPortStart", "DebugPortStop"]
    """
    from pyocd.coresight.coresight_target import CoreSightTarget

    if getattr(CoreSightTarget, "_clean_debug_seq_patched", False):
        return
    orig = CoreSightTarget.call_pre_discovery_debug_sequence

    def patched(self, sequence):
        if sequence == "DebugPortStart":
            return False
        return orig(self, sequence)

    CoreSightTarget.call_pre_discovery_debug_sequence = patched
    CoreSightTarget._clean_debug_seq_patched = True


def _swj_packet(length, bits):
    packet = bytearray([0x12, 0 if length == 256 else length])
    for _ in range((length + 7) // 8):
        packet.append(bits & 0xFF)
        bits >>= 8
    return bytes(packet)


def _dap_transfer(iface, req, value=None, wait_retries=100):
    """One CMSIS-DAP DAP_Transfer; returns (ack, data_or_None)."""
    cmd = bytes([0x05, 0x00, 0x01, req])
    if value is not None:
        cmd += struct.pack("<I", value)
    resp = b""
    ack = None
    for _ in range(wait_retries):
        resp = iface.raw_command(cmd)
        if len(resp) < 3 or resp[0] != 0x05:
            return None, None
        ack = resp[2] & 0x07
        if ack != 0b010:  # WAIT: retry
            break
        time.sleep(0.002)
    data = None
    if value is None and len(resp) >= 7:
        data = struct.unpack_from("<I", resp, 3)[0]
    return ack, data


def _dap_swd_wake(iface, adi_version=0):
    """Wake DP using Probe-before-Dormant. Returns (dpidr, dormant_used)."""
    ACK_OK = 0b001
    for length, bits in ((51, 0xFFFFFFFFFFFFFF),
                         (16, 0xE79E),
                         (51, 0xFFFFFFFFFFFFFF),
                         (8, 0)):
        iface.raw_command(_swj_packet(length, bits))
    ack, dpidr = _dap_transfer(iface, 0x02)  # DPIDR read
    if ack == ACK_OK and dpidr not in (None, 0, 0xFFFFFFFF):
        return dpidr, False
    if adi_version == 5:
        raise ConnectionError(
            f"DPIDR read ACK={ack} (--adi-version 5, no dormant sent)")
    if ack not in (0, None) and adi_version == 0:
        raise ConnectionError(f"DPIDR read ACK={ack:#b}, not dormant")
    for length, bits in ((51, 0xFFFFFFFFFFFFFF),
                         (39, 0x33BBBBBA),
                         (136, 0x19BC0EA2E3DDAFE986852D956209F392FF),
                         (12, 0x01A0),
                         (51, 0xFFFFFFFFFFFFFF),
                         (2, 0)):
        iface.raw_command(_swj_packet(length, bits))
    ack, dpidr = _dap_transfer(iface, 0x02)
    if ack != ACK_OK or dpidr in (None, 0, 0xFFFFFFFF):
        raise ConnectionError(
            f"DPIDR read after dormant activation ACK={ack}")
    return dpidr, True


def _dap_power_up_dp(iface):
    """Abort any stalled AP transfer (0x1F) and power up DP."""
    ACK_OK = 0b001
    # DP.ABORT: DAPABORT(0x01) + sticky clear(0x1E) = 0x1F
    _dap_transfer(iface, 0x00, 0x1F)
    _dap_transfer(iface, 0x08, 0x00000000)  # DP.SELECT = bank 0
    ack, _ = _dap_transfer(iface, 0x04, 0x50000000)  # CTRL/STAT power-up
    if ack != ACK_OK:
        raise ConnectionError(f"CTRL/STAT write ACK={ack}")
    for _ in range(50):
        ack, ctrl = _dap_transfer(iface, 0x06)  # CTRL/STAT read
        if ack == ACK_OK and ctrl is not None and \
                (ctrl & 0xA0000000) == 0xA0000000:
            return
        time.sleep(0.005)
    raise ConnectionError("DP power-up ACKs never set (DP not ready)")


def _dap_mem_write32(iface, addr, value):
    ACK_OK = 0b001
    ack, _ = _dap_transfer(iface, 0x05, addr)   # AP TAR
    if ack != ACK_OK:
        return False
    ack, _ = _dap_transfer(iface, 0x0D, value)  # AP DRW write
    return ack == ACK_OK


def _dap_mem_read32(iface, addr):
    ACK_OK = 0b001
    ack, _ = _dap_transfer(iface, 0x05, addr)  # AP TAR
    if ack != ACK_OK:
        return None
    # CMSIS-DAP DAP_Transfer automatically issues the trailing DP RDBUFF
    # for an AP read and returns the actual 32-bit word directly.
    ack, val = _dap_transfer(iface, 0x0F)      # AP DRW read
    return val if ack == ACK_OK else None


def raw_swd_reset_and_halt(host, frequency=2000000, adi_version=0,
                           force_pin_reset=False):
    """Reset target and halt cleanly at instruction 0 of Reset_Handler.

    Prefers the ESP32-side atomic EL_RESET_HALT vendor command (<1 ms
    window after nRESET release). Falls back to PC-side SWD commands on
    older ESP32 firmware:
      - If AP is reachable and not force_pin_reset: writes DHCSR halt +
        DEMCR.VC_CORERESET + AIRCR.SYSRESETREQ (preserves debug logic on
        M251/M252 where pin nRESET clears DEMCR).
      - If AP is stuck (sleep/lockup) or force_pin_reset: pulses nRESET,
        immediately re-wakes DP, halts core, arms VC_CORERESET, then issues
        SYSRESETREQ so the core lands cleanly at instruction 0.

    Returns dict: {"dpidr", "dhcsr", "dormant", "via_fw", "halted"}.
    """
    DHCSR = 0xE000EDF0
    DEMCR = 0xE000EDFC
    AIRCR = 0xE000ED0C
    S_HALT = 1 << 17

    iface = ElaphureLinkInterface(host)
    try:
        iface.open()
        iface.raw_command(bytes([0x02, 0x01]))  # DAP_Connect SWD
        iface.raw_command(bytes([0x11]) + struct.pack("<I", frequency))
        # DAP_TransferConfigure: idle=0, wait_retry=500, match_retry=100
        iface.raw_command(bytes([0x04, 0]) + struct.pack("<HH", 500, 100))

        # 1) Prefer ESP32-side atomic reset+halt if firmware supports it.
        flags = RESET_HALT_CATCH_RESET | (
            RESET_HALT_FORCE_PIN if force_pin_reset else 0)
        fw_res = iface.reset_and_halt(adi_version=adi_version, flags=flags)
        if fw_res is not None:
            status, dpidr, dhcsr = fw_res
            if status == 0 and (dhcsr & S_HALT):
                return {
                    "dpidr": dpidr,
                    "dhcsr": dhcsr,
                    "dormant": adi_version == 6,
                    "via_fw": True,
                    "halted": True,
                }

        # 2) PC-side fallback.
        def _init_ap():
            _dap_transfer(iface, 0x08, 0x00000000)  # SELECT AP0 bank 0
            ack, _ = _dap_transfer(iface, 0x01, 0x23000052)  # AP CSW 32-bit
            return ack == 0b001

        def _sysreset_catch():
            if not _init_ap():
                return None
            if not _dap_mem_write32(iface, DHCSR, 0xA05F0003):
                return None
            if not _dap_mem_write32(iface, DEMCR, 0x01000001):
                return None
            # Trigger SYSRESETREQ; target halts at instruction 0 via VC_CORERESET.
            _dap_mem_write32(iface, AIRCR, 0x05FA0004)
            dhcsr = 0
            for _ in range(80):
                time.sleep(0.005)
                val = _dap_mem_read32(iface, DHCSR)
                if val is not None:
                    dhcsr = val
                    if val & S_HALT:
                        _dap_mem_write32(iface, DEMCR, 0x00000000)
                        return dhcsr
                else:
                    _dap_transfer(iface, 0x00, 0x1F)
            return dhcsr

        dpidr = 0
        dormant = False
        if not force_pin_reset:
            try:
                dpidr, dormant = _dap_swd_wake(iface, adi_version)
                _dap_power_up_dp(iface)
                dhcsr = _sysreset_catch()
                if dhcsr is not None and (dhcsr & S_HALT):
                    return {
                        "dpidr": dpidr,
                        "dhcsr": dhcsr,
                        "dormant": dormant,
                        "via_fw": False,
                        "halted": True,
                    }
            except Exception:
                pass

        # Pin-reset recovery path: hold nRESET, wake & power up DP while
        # held, release nRESET, then immediately halt + SYSRESETREQ catch.
        iface.raw_command(bytes([0x10, 0x00, 0x80]) + struct.pack("<I", 10000))
        try:
            dpidr, dormant = _dap_swd_wake(iface, adi_version)
            _dap_power_up_dp(iface)
        finally:
            iface.raw_command(bytes([0x10, 0x80, 0x80]) + struct.pack("<I", 0))

        # Tightly try halting immediately after nRESET release.
        dhcsr = 0
        for _ in range(10):
            try:
                _dap_transfer(iface, 0x00, 0x1F)
                got = _sysreset_catch()
                if got is not None and (got & S_HALT):
                    dhcsr = got
                    break
            except Exception:
                pass
            time.sleep(0.01)
            # Some chips re-enter dormant or need DP re-wake after pin reset.
            try:
                dpidr, dormant = _dap_swd_wake(iface, adi_version)
                _dap_power_up_dp(iface)
            except Exception:
                pass

        return {
            "dpidr": dpidr,
            "dhcsr": dhcsr,
            "dormant": dormant,
            "via_fw": False,
            "halted": bool(dhcsr & S_HALT),
        }
    finally:
        try:
            iface.close()
        except Exception:
            pass


class ElaphureLinkInterface(Interface):
    """CMSIS-DAP transport over elaphureLink vendor async framing."""

    def __init__(self, host=None, port=None):
        super().__init__()
        self._host = host or DEFAULT_HOST
        self._port = port or DEFAULT_PORT
        self._sock = None
        self._rxbuf = bytearray()
        self._led_supported = True
        self.vendor_name = "windowsair"
        self.product_name = "CMSIS-DAP v2 (elaphureLink)"
        self.serial_number = f"elaphurelink:{self._host}:{self._port}"
        self.packet_count = 255
        self.packet_size = 512

    @property
    def is_bulk(self):
        # Report v2 so pyOCD reads firmware version etc. Framing is ours.
        return True

    def _recv_exact(self, n):
        while len(self._rxbuf) < n:
            chunk = self._sock.recv(4096)
            if not chunk:
                raise ConnectionError("board closed connection")
            self._rxbuf += chunk
        out = bytes(self._rxbuf[:n])
        del self._rxbuf[:n]
        return out

    def open(self):
        if os.environ.get("DAPLINK_TUNNEL_PROXY") == "1":
            self._sock = _connect_via_tunnel(self._host, self._port, 15.0)
        else:
            self._sock = _connect_direct(self._host, self._port, 15.0)
        try:
            # Handshake gets a short timeout: a hung board service
            # accepts TCP but never answers, and waiting the full
            # 60 s DAP timeout per retry only delays the failure.
            # DERP RTT is ~235 ms, so 15 s is still generous.
            self._sock.settimeout(15.0)
            # DAP packets are small and latency-sensitive; Nagle would
            # hold pipelined packets until an ACK arrives (~235 ms
            # over DERP), serializing bursts that pyOCD meant to
            # pipeline. The board already sets TCP_NODELAY on its
            # side (tcp_server.c).
            self._sock.setsockopt(socket.IPPROTO_TCP,
                                  socket.TCP_NODELAY, 1)
            self._sock.setsockopt(socket.SOL_SOCKET,
                                  socket.SO_KEEPALIVE, 1)
            if hasattr(socket, "SIO_KEEPALIVE_VALS"):
                try:
                    # Windows keepalive: 5s idle, 1s probe interval
                    self._sock.ioctl(socket.SIO_KEEPALIVE_VALS, (1, 5000, 1000))
                except OSError:
                    pass
            else:
                for opt, val in (("TCP_KEEPIDLE", 5),
                                 ("TCP_KEEPINTVL", 2),
                                 ("TCP_KEEPCNT", 3)):
                    if hasattr(socket, opt):
                        try:
                            self._sock.setsockopt(socket.IPPROTO_TCP,
                                                  getattr(socket, opt), val)
                        except OSError:
                            pass
            # elaphureLink handshake
            self._sock.sendall(struct.pack(">III", EL_LINK_IDENTIFIER,
                                           0, 0x10000))
            ident, cmd, ver = struct.unpack(">III", self._recv_exact(12))
            if ident != EL_LINK_IDENTIFIER or cmd != 0:
                raise ConnectionError(
                    f"handshake mismatch ident=0x{ident:08x} cmd={cmd}")
            # Enter vendor async scope (length-prefixed framing)
            self._sock.sendall(bytes([EL_VENDOR_PREFIX,
                                      EL_SCOPE_ENTER, 0, 0]))
            resp = self._recv_exact(4)
            if resp[0] != EL_VENDOR_PREFIX:
                raise ConnectionError(f"scope enter failed: {resp.hex()}")
        except Exception:
            # Do not leak the socket on handshake failure: the board
            # serves one session, and a half-open connection left
            # behind can block the next attempt.
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
            raise
        self._sock.settimeout(15.0)

    def force_close(self):
        """Immediately close the TCP socket without sending teardown packets."""
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    def close(self):
        if self._sock is not None:
            try:
                self._sock.settimeout(2.0)
                self._sock.sendall(
                    bytes([EL_VENDOR_PREFIX, EL_SCOPE_EXIT, 0, 0]))
            except OSError:
                pass
            self.force_close()

    def write(self, data):
        data = bytes(data)
        header = bytes([EL_VENDOR_PREFIX, EL_NATIVE_PASSTHROUGH,
                        (len(data) >> 8) & 0xFF, len(data) & 0xFF])
        self._sock.sendall(header + data)

    def read(self):
        header = self._recv_exact(4)
        if header[0] != EL_VENDOR_PREFIX:
            raise ConnectionError(f"bad response header {header.hex()}")
        length = (header[2] << 8) | header[3]
        if length == 0:
            # The board firmware forwards DAP_ExecuteCommand's return
            # value as the payload length; a command that produced no
            # response (or a framing desync) therefore arrives as a
            # zero-length frame. Never hand b"" to pyOCD: its
            # _decode_transfer_data indexes data[0] unchecked and dies
            # with IndexError mid-flash. Raise a transport error so
            # the caller can reconnect and retry the whole attempt.
            raise ConnectionError(
                "zero-length DAP response frame from board "
                f"(header {header.hex()}); transport desync or "
                "empty firmware response")
        return self._recv_exact(length)

    def reset_and_halt(self, adi_version=0, flags=RESET_HALT_CATCH_RESET):
        """Ask the ESP32 board to perform atomic hardware reset + halt.

        Returns (status, dpidr, dhcsr) when supported by board firmware,
        or None if the board runs older firmware without EL_RESET_HALT.
        Must be called when no DAP response is outstanding.
        """
        if self._sock is None or self._host in _RESET_HALT_UNSUPPORTED:
            return None
        payload = bytes([
            EL_VENDOR_PREFIX, EL_RESET_HALT, 0, 2,
            adi_version & 0xFF, flags & 0xFF,
        ])
        try:
            self._sock.sendall(payload)
            self._sock.settimeout(3.0)
            try:
                hdr = self._recv_exact(4)
                if hdr[0] != EL_VENDOR_PREFIX:
                    raise ConnectionError(f"bad reset_halt header {hdr.hex()}")
                status = hdr[1]
                length = (hdr[2] << 8) | hdr[3]
                body = self._recv_exact(length) if length else b""
            finally:
                self._sock.settimeout(15.0)
            if len(body) >= 8:
                dpidr, dhcsr = struct.unpack_from("<II", body, 0)
            else:
                dpidr, dhcsr = 0, 0
            return status, dpidr, dhcsr
        except TimeoutError:
            # Older firmware hits default: ret=0 (sends 0 bytes); stream stays
            # synchronized, mark unsupported for this host in this process.
            _RESET_HALT_UNSUPPORTED.add(self._host)
            return None
        except Exception:
            _RESET_HALT_UNSUPPORTED.add(self._host)
            return None

    def set_led_phase(self, phase, percent=None):
        """Announce flashing phase to the board's RGB status LED.

        phase: LED_IDLE/LED_ERASE/LED_PROGRAM/LED_VERIFY. Must be
        called when no DAP response is outstanding (phase boundaries
        in fast_flash.py), since it reads its own response inline.
        Never raises: old firmware ignores unknown vendor types and
        sends no response, so use a short timeout and give up on LED
        updates for the rest of the session after the first failure.
        """
        if self._sock is None or not self._led_supported:
            return
        # percent: overall flashing progress for the LCD bar
        # (firmware_ksdiy). Older firmware rejects the 2-byte
        # payload; fall back to phase-only for the session.
        if percent is not None and not getattr(self, "_progress_supported", True):
            percent = None
        try:
            if percent is None:
                payload = bytes([EL_VENDOR_PREFIX, EL_LED_PHASE, 0, 1,
                                 phase & 0xFF])
            else:
                payload = bytes([EL_VENDOR_PREFIX, EL_LED_PHASE, 0, 2,
                                 phase & 0xFF,
                                 max(0, min(100, int(percent)))])
            self._sock.sendall(payload)
            self._sock.settimeout(2.0)
            try:
                resp = self._recv_exact(4)
            finally:
                self._sock.settimeout(15.0)
            if resp[0] != EL_VENDOR_PREFIX or resp[1] != 0:
                if percent is not None:
                    self._progress_supported = False
                    return self.set_led_phase(phase)
                raise ConnectionError(f"led phase rejected: {resp.hex()}")
        except Exception as exc:  # LED must never break flashing
            self._led_supported = False
            print(f"warning: LED phase update failed ({exc}); "
                  "continuing without LED indication", flush=True)

    def raw_command(self, data):
        """Send one raw CMSIS-DAP command, return its response bytes.

        For recovery sequences (dormant wake, DP power-down, pin
        reset) that must run outside a pyOCD session. Caller must
        ensure no DAP response is outstanding.
        """
        self.write(bytes(data))
        return self.read()

    def read_swo(self):
        raise NotImplementedError("SWO not supported over elaphureLink")


def make_probe(host=None, port=None):
    """Build a pyOCD CMSISDAPProbe backed by the elaphureLink transport."""
    from pyocd.probe.cmsis_dap_probe import CMSISDAPProbe
    from pyocd.probe.pydapaccess.dap_access_cmsis_dap import DAPAccessCMSISDAP

    interface = ElaphureLinkInterface(host, port)
    link = DAPAccessCMSISDAP(None, interface)
    return CMSISDAPProbe(link)
