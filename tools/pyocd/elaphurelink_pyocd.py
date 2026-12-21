#!/usr/bin/env python3
"""pyOCD transport interface for the Wi-Fi DAPLink board (elaphureLink).

The board (YD-ESP32S3 running wireless-esp8266-dap + MicroLink) joins the
tailnet itself, so the probe is reachable at its tailnet address
(default 100.100.67.5:3240) from any tailnet node, including a GitHub
Actions runner that joined via the Tailscale action.

Protocol: elaphureLink handshake, then vendor async scope where every
CMSIS-DAP command is length-prefixed both ways:

  request:  [0x88, 0x01, len_hi, len_lo, <cmsis-dap command...>]
  response: [0x88, status, len_hi, len_lo, <cmsis-dap response...>]

This makes the TCP stream robust against segmentation/coalescing and
allows pyOCD's deferred-transfer pipelining.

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
import os
import socket
import struct
from urllib.parse import urlparse

from pyocd.probe.pydapaccess.interface.interface import Interface

EL_LINK_IDENTIFIER = 0x8A656C70
EL_VENDOR_PREFIX = 0x88
EL_NATIVE_PASSTHROUGH = 0x01
EL_SCOPE_ENTER = 0x02
EL_SCOPE_EXIT = 0x03
EL_LED_PHASE = 0x04

# LED phases for set_led_phase() (board firmware >= LED status feature)
LED_IDLE = 0
LED_ERASE = 1
LED_PROGRAM = 2
LED_VERIFY = 3

DEFAULT_HOST = os.environ.get("DAPLINK_HOST", "100.100.67.5")
DEFAULT_PORT = int(os.environ.get("DAPLINK_PORT", "3240"))


def _connect_direct(host, port, timeout):
    return socket.create_connection((host, port), timeout=timeout)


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
        self._sock.settimeout(60.0)

    def close(self):
        if self._sock is not None:
            try:
                self._sock.sendall(
                    bytes([EL_VENDOR_PREFIX, EL_SCOPE_EXIT, 0, 0]))
            except OSError:
                pass
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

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
                self._sock.settimeout(60.0)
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
