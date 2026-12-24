#!/usr/bin/env python3
"""Batch-flash build artifacts to a NuMicro board and capture UART.

One standardized deploy flow for every series (no per-series script
or workflow): after connecting to the DAP board, the target series
is detected from REG_PDID at 0x40000000, read through a generic
Cortex-M pyOCD session before any CMSIS pack is installed. The
matching series profile (SERIES_PROFILES below) then provides the
CMSIS pack to download dynamically, the pyOCD target/FLM defaults,
APROM base/size for special-image classification, and whether the
DP needs ADIv6 dormant activation. An unknown PDID aborts with the
PDID printed; nothing is flashed on a guess.

For each .hex produced by the VSCode build workflow (the
``firmware-artifacts`` artifact, which preserves the SampleCode tree):

  1. print ``📄[<idx>/<total>] <path> (<size> bytes)``; on GitHub
     Actions each image's log is wrapped in a collapsible
     ``::group::``/``::endgroup::`` section with that line as title
  2. flash it with fast_flash.py (Intel HEX segment addresses)
     through the Wi-Fi DAPLink board
  3. capture the target UART (TCP2UART, port 1234) for up to
     --run-seconds (default 2) after flashing; the target is reset
     and resumed by fast_flash, so this is its boot/run output
  4. print the UART output, classify the result, move to the next

One failure never stops the batch, but --max-consecutive-flash-fail
(default 2) aborts it: that many flash failures in a row almost
certainly means the target locked up. Results are written as JSON
and a Markdown summary after every image, so a job timeout or abort
still leaves a partial summary. Classification per image:

  ok          flashed, UART produced output
  no-uart     flashed, no UART output within the run window
  flash-fail  fast_flash failed (connect/erase/program/verify)
  skipped     image larger than APROM or empty
  skipped-special
              LDROM/ISP/Secure/NonSecure/NuBL/XOM/Loader image, or
              any image whose HEX segments do not start at the
              series APROM base / extend past APROM: not a
              standalone APROM program, not flashed by default
              because booting one from APROM can lock up the
              target. Pass --include-special to flash anyway
              (fast_flash programs the HEX addresses as-is).

Usage (CI and local VM alike; set DAPLINK_TUNNEL_PROXY=1 on the VM):
  batch_deploy.py --artifacts-dir artifacts \
      [--series auto|m251|m5531] [--pack PATH] \
      [--context llvm|gcc|armclang|all] [--project-filter TEXT] \
      [--shard-index 0 --shard-count 4] [--limit N] [--run-seconds 2] \
      [--host BOARD_HOST]
  batch_deploy.py --detect-only --host BOARD_HOST
"""
import argparse
import json
import os
import re
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

from elaphurelink_pyocd import (
    _dap_mem_read32,
    _dap_power_up_dp,
    _dap_swd_wake,
    _dap_transfer,
    install_clean_debug_sequences,
    install_probe_before_dormant_swj,
    resolve_host,
)

REG_PDID = 0x40000000

# Series profiles, keyed by --series name. Detection matches PDID
# against (mask, values) rules; add a series by adding one entry
# (M253/M3351/M55M1/NUC121 PDID encodings are not verified yet, so
# they intentionally have no entry and fail cleanly as unknown).
# PDID evidence:
#   M251 family: BSP bpwm.c distinguishes M254/M256/M258 by
#     PDID & 0xFF00 == 0x5400/0x5600/0x5800; real boards read
#     0x00f25210 (M252) and 0x00f25841 (M258); matching uses
#     the full 0x00F2xx00 prefix so random PDIDs cannot alias
#     into this family. M251 == 0x00F25100 follows the encoding.
#   M5531: real board reads 0xa2000060; matched on the top half
#     until more variants are verified.
SERIES_PROFILES = {
    "m251": {
        "label": "M251/M252/M254/M256/M258 (Cortex-M23)",
        "pdid_mask": 0xFFFFFF00,
        "pdid_values": {0x00F25100, 0x00F25200, 0x00F25400,
                        0x00F25600, 0x00F25800},
        "pack_name": "Nuvoton.NuMicroM23_DFP.1.0.10.pack",
        "pack_url": "https://raw.githubusercontent.com/OpenNuvoton/"
                    "cmsis-packs/master/Nuvoton_DFP/"
                    "Nuvoton.NuMicroM23_DFP.1.0.10.pack",
        "target": "m252kg6ae",
        "flm": "M251_AP_256.FLM",
        "aprom_base": 0x00000000,
        "aprom_size": 256 * 1024,  # M252KG6AE, the csolution device
        "dormant": False,  # ADIv5 DP
    },
    "m5531": {
        "label": "M5531 (Cortex-M55)",
        "pdid_mask": 0xFFFF0000,
        "pdid_values": {0xA2000000},
        "pack_name": "Nuvoton.NuMicroM55_DFP.3.1.5.pack",
        "pack_url": "https://raw.githubusercontent.com/OpenNuvoton/"
                    "cmsis-packs/master/Nuvoton_DFP/"
                    "Nuvoton.NuMicroM55_DFP.3.1.5.pack",
        "target": "m5531h2ljae",
        "flm": "M5531_AP_2M.FLM",
        "aprom_base": 0x00100000,
        "aprom_size": 2 * 1024 * 1024,
        "dormant": True,  # ADIv6 DP powers up dormant
    },
}


def profile_for_pdid(pdid):
    """(series_name, profile) for a PDID value, or (None, None)."""
    for name, prof in SERIES_PROFILES.items():
        if pdid & prof["pdid_mask"] in prof["pdid_values"]:
            return name, prof
    return None, None


def _swj_packet(length, bits):
    packet = bytearray([0x12, 0 if length == 256 else length])
    for _ in range((length + 7) // 8):
        packet.append(bits & 0xFF)
        bits >>= 8
    return bytes(packet)


def _dap_transfer(iface, req, value=None):
    """One CMSIS-DAP DAP_Transfer; returns (ack, data_or_None)."""
    import struct as _struct
    cmd = bytes([0x05, 0x00, 0x01, req])
    if value is not None:
        cmd += _struct.pack("<I", value)
    for _ in range(100):
        resp = iface.raw_command(cmd)
        if len(resp) < 3 or resp[0] != 0x05:
            return None, None
        ack = resp[2] & 0x07
        if ack != 0b010:  # WAIT: retry same transfer
            break
        time.sleep(0.005)
    data = None
    if value is None and len(resp) >= 7:
        data = _struct.unpack_from("<I", resp, 3)[0]
    return ack, data



def _probe_log(msg, color="36"):
    """Colored probe-flow log (cyan step, green ok, yellow warn,
    red fail). NO_COLOR env or non-tty disables colors."""
    if os.environ.get("NO_COLOR") or not sys.stdout.isatty():
        print(f"[probe] {msg}", flush=True)
    else:
        print(f"\033[{color}m[probe] {msg}\033[0m", flush=True)


def raw_dp_probe(host, frequency=2000000, adi_version=0):
    """ADIv5/ADIv6 DP detection + init, then read REG_PDID raw.

    Uses Probe-before-Dormant (never sends dormant activation to an
    already-awake ADIv6 DP or to an ADIv5 DP) and DP.ABORT=0x1F
    (including DAPABORT) to clear any stalled AP transfer.
    Returns (pdid, dormant_used). Raises ConnectionError.
    """
    import struct as _struct
    from elaphurelink_pyocd import ElaphureLinkInterface, RESET_HALT_CATCH_RESET
    ACK_OK = 0b001
    iface = ElaphureLinkInterface(host)
    try:
        _probe_log(f"connect {host} adi_version={adi_version}")
        iface.open()
        iface.raw_command(bytes([0x02, 0x01]))  # DAP_Connect SWD
        iface.raw_command(bytes([0x11]) + _struct.pack("<I", frequency))
        # Generous WAIT retry count for Wi-Fi / busy AHB
        iface.raw_command(bytes([0x04, 0]) + _struct.pack("<HH", 500, 100))

        # Prefer ESP32 atomic reset-and-halt if board firmware supports it:
        # leaves target halted cleanly at instruction 0 of Reset_Handler.
        fw_res = iface.reset_and_halt(adi_version=adi_version,
                                      flags=RESET_HALT_CATCH_RESET)
        dormant = False
        if fw_res is not None and fw_res[0] == 0:
            _probe_log(f"fw atomic reset_and_halt OK "
                       f"dpidr=0x{fw_res[1]:08x} dhcsr=0x{fw_res[2]:08x}",
                       "32")
            dormant = (adi_version == 6)
        else:
            # Try waking an already-reachable DP first (no blind nRESET).
            woke = False
            try:
                dpidr, dormant = _dap_swd_wake(iface, adi_version)
                _probe_log(f"DPIDR=0x{dpidr:08x} dormant={dormant}", "32")
                _dap_power_up_dp(iface)
                woke = True
            except Exception as exc:
                _probe_log(f"direct DP wake failed ({exc}); pulsing nRESET",
                           "33")
            if not woke:
                _probe_log("assert nRESET (hold during DP wake)")
                iface.raw_command(bytes([0x10, 0x00, 0x80])
                                  + _struct.pack("<I", 10000))
                try:
                    dpidr, dormant = _dap_swd_wake(iface, adi_version)
                    _probe_log(f"DPIDR=0x{dpidr:08x} dormant={dormant}", "32")
                    _dap_power_up_dp(iface)
                finally:
                    _probe_log("release nRESET (AP access)")
                    iface.raw_command(bytes([0x10, 0x80, 0x80])
                                      + _struct.pack("<I", 0))
                time.sleep(0.01)

        _probe_log("SELECT AP0, MEM-AP read PDID")
        _dap_transfer(iface, 0x00, 0x1F)  # DAPABORT + clear sticky flags
        _dap_transfer(iface, 0x08, 0x00000000)
        ack, _ = _dap_transfer(iface, 0x01, 0x23000052)
        if ack != ACK_OK:
            raise ConnectionError(f"AP CSW write ACK={ack}")
        pdid = _dap_mem_read32(iface, REG_PDID)
        if pdid is None:
            raise ConnectionError("AP DRW read PDID failed")
        if profile_for_pdid(pdid)[0] is None:
            pdid2 = _dap_mem_read32(iface, REG_PDID)
            if pdid2 is not None and profile_for_pdid(pdid2)[0] is not None:
                pdid = pdid2
        _probe_log(f"PDID=0x{pdid:08x}", "32")
        return pdid, dormant
    finally:
        try:
            iface.close()
        except Exception:
            pass


def read_pdid(host, frequency=2000000, attempts=2,
              adi_version=0):
    """Read REG_PDID through raw SWD probe, falling back to generic pyOCD.

    Respects adi_version strictly: ADIv5 (5) never sends dormant activation;
    ADIv6 (6) and auto (0) use Probe-before-Dormant.
    Returns (pdid, dormant_used).
    """
    os.environ.setdefault("DAPLINK_HOST", host)
    try:
        return raw_dp_probe(host, frequency, adi_version)
    except Exception as exc:
        print(f"raw DP probe failed ({exc}); falling back to "
              "pyOCD session probe", flush=True)
    from elaphurelink_pyocd import make_probe
    from pyocd.core.session import Session
    install_probe_before_dormant_swj()
    install_clean_debug_sequences()
    last_exc = None
    if adi_version == 5:
        combos = ((False, "attach"), (False, "under-reset"))
    elif adi_version == 6:
        combos = ((True, "attach"), (True, "under-reset"))
    else:
        combos = ((False, "attach"), (True, "attach"),
                  (False, "under-reset"), (True, "under-reset"))
    for dormant, connect_mode in combos:
        for attempt in range(1, attempts + 1):
            session = None
            try:
                probe = make_probe(host=host)
                session = Session(probe, options={
                    "target_override": "cortex_m",
                    "frequency": frequency,
                    "connect_mode": connect_mode,
                    "dap_swj_use_dormant": dormant,
                })
                session.open()
                pdid = session.target.read32(REG_PDID)
                session.close()
                return pdid, dormant
            except Exception as exc:
                last_exc = exc
                print(f"PDID probe dormant={dormant} "
                      f"connect={connect_mode} "
                      f"attempt {attempt}/{attempts} failed: {exc}",
                      flush=True)
                if session is not None:
                    try:
                        session.close()
                    except Exception:
                        pass
                if isinstance(exc, TimeoutError) or \
                        "proxy closed" in str(exc):
                    raise ConnectionError(
                        f"board {host} never answered the "
                        f"elaphureLink handshake ({exc}); DAP "
                        "service hung, owned by another session, "
                        "or off the tailnet")
                time.sleep(2)
    raise ConnectionError(
        f"cannot read REG_PDID from {host}: {last_exc}")


def ensure_pack(profile, pack_arg, pack_dir):
    """Local pack path: explicit --pack wins, else download the
    profile's CMSIS pack (cached under --pack-dir)."""
    if pack_arg:
        return pack_arg
    import urllib.request
    dest = Path(pack_dir) / profile["pack_name"]
    if dest.is_file() and dest.stat().st_size > 0:
        print(f"CMSIS pack cached: {dest}", flush=True)
        return str(dest)
    dest.parent.mkdir(parents=True, exist_ok=True)
    print(f"downloading CMSIS pack {profile['pack_name']} "
          f"from {profile['pack_url']}", flush=True)
    urllib.request.urlretrieve(profile["pack_url"], dest)
    print(f"CMSIS pack downloaded: {dest} "
          f"({dest.stat().st_size} bytes)", flush=True)
    return str(dest)

CONTEXT_DIRS = {"llvm": ["LLVM"], "gcc": ["GNUC"],
                "armclang": ["ARMCLANG"],
                "all": ["LLVM", "GNUC", "ARMCLANG"]}
# Images that are not standalone APROM programs. Skipped by default
# (see skipped-special above); --include-special flashes them anyway.
# Delimiters matter: a bare "ISP" would also match RTC_Time_Display.
SPECIAL_RE = re.compile(
    r"(^|[/_])(LDROM|ISP|XOM|Secure|NonSecure|NuBL\d*|DirectBoot|"
    r"Bootloader|Loader)([/_.]|$)",
    re.IGNORECASE)
# Images that unconditionally enter power-down (CLK_PowerDown with no
# getchar gate and no self-wake timer) and wait for an external wake
# source. Once flashed and reset, SWD goes away and every following
# image fails connect with "Target not detected" (M251 PC batch
# 2026-12-22: SYS_DPDMode_Wakeup at [50/248] killed [51]-[55]).
# Name-only matching is not enough: I2C_Wakeup_Slave and
# SYS_BODWakeup have no "PowerDown" in the name, while
# RTC_Alarm_Wakeup / TIMER_TimeoutWakeup self-wake and
# ACMP_Wakeup / UART_Wakeup / USCI_*_Wakeup wait on getchar first,
# so those stay deployable. --include-special flashes these anyway.
POWERDOWN_RE = re.compile(
    r"(SYS_DPDMode_Wakeup|SYS_PowerDownMode|"
    r"SYS_PowerDown_MinCurrent|TK_PowerDownMode|GPIO_PowerDown|"
    r"I2C_Wakeup_Slave|SYS_BODWakeup)([/_.]|$)")

# Images more likely to perturb MPU, WDT, clocks, or low-power states.
# With --defer-risky they are sorted to the end of the shard so normal
# images complete first.
RISKY_RE = re.compile(
    r"(PowerDown|Wakeup|DPDMode|SPDMode|NPDMode|TicklessIdle|"
    r"MPU|WDT|WWDT|BOD|LVD|ClockDetector|TrustZone|Hard_Fault)",
    re.IGNORECASE)


def special_reason(rel, segments, profile):
    """Why an image is not a standalone APROM program, or ''.

    Path names alone miss cases (ISP images live under SampleCode/ISP
    but link at LDROM 0x00100000), so segment addresses decide: a
    standalone APROM image starts at 0x00000000 and stays inside
    APROM. MultiBoot Boot1-3 (APROM offsets) and LDROM/ISP images
    fail the start-address test.
    """
    rel_posix = rel.replace("\\", "/")
    if SPECIAL_RE.search(rel_posix):
        return "special image path (LDROM/ISP/Secure/XOM/...)"
    if POWERDOWN_RE.search(rel_posix):
        return ("power-down image: enters CLK_PowerDown and waits "
                "for an external wake source, SWD unavailable "
                "after reset")
    if not segments:
        return ""
    base, size = profile["aprom_base"], profile["aprom_size"]
    if segments[0][0] != base:
        return (f"first segment at 0x{segments[0][0]:08x}, "
                f"not APROM base 0x{base:08x}")
    end = max(addr + len(data) for addr, data in segments)
    if end > base + size:
        return f"segments extend to 0x{end:08x}, past APROM"
    return ""


def discover(root: Path, context: str, project_filter: str):
    """All build-output .hex files: <proj>/VSCode/out/<name>/<COMP>/..."""
    bins = []
    for comp in CONTEXT_DIRS[context]:
        bins += root.rglob(f"out/*/{comp}/**/*.hex")
    bins = sorted({b for b in bins if b.is_file()})
    if project_filter:
        bins = [b for b in bins if project_filter in str(b)]
    return bins


class UartCapture:
    """TCP2UART connection collecting timestamped chunks in a thread."""

    def __init__(self, host, port):
        self.host, self.port = host, port
        self.chunks = []          # (monotonic_ts, bytes)
        self.sock = None
        self.thread = None
        self.stop = threading.Event()

    def _open_sock(self):
        if os.environ.get("DAPLINK_TUNNEL_PROXY") == "1":
            from elaphurelink_pyocd import _connect_via_tunnel
            s = _connect_via_tunnel(self.host, self.port, 15.0)
        else:
            s = socket.create_connection((self.host, self.port), 15.0)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        if hasattr(socket, "SIO_KEEPALIVE_VALS"):
            try:
                s.ioctl(socket.SIO_KEEPALIVE_VALS, (1, 5000, 1000))
            except OSError:
                pass
        else:
            for opt, val in (("TCP_KEEPIDLE", 5),
                             ("TCP_KEEPINTVL", 2),
                             ("TCP_KEEPCNT", 3)):
                if hasattr(socket, opt):
                    try:
                        s.setsockopt(socket.IPPROTO_TCP,
                                     getattr(socket, opt), val)
                    except OSError:
                        pass
        s.settimeout(0.5)
        return s

    def start(self):
        self.sock = self._open_sock()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while not self.stop.is_set():
            if self.sock is None:
                try:
                    self.sock = self._open_sock()
                except OSError:
                    time.sleep(1.0)
                    continue
            try:
                data = self.sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                data = b""
            if not data:
                # Reconnect automatically if Wi-Fi momentarily dropped TCP2UART.
                try:
                    self.sock.close()
                except OSError:
                    pass
                self.sock = None
                time.sleep(1.0)
                continue
            self.chunks.append((time.monotonic(), data))

    def bytes_since(self, ts):
        return b"".join(d for t, d in self.chunks if t >= ts)

    def close(self):
        self.stop.set()
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass
        if self.thread:
            self.thread.join(timeout=2)


def flash_one_subprocess(bin_path, args):
    """Legacy per-image subprocess flasher (opt-in via --subprocess-flash)."""
    cmd = [sys.executable, str(Path(__file__).parent / "fast_flash.py"),
           str(bin_path),
           "--target", args.target,
           "--pack", args.pack,
           "--flm", args.profile["flm"],
           "--frequency", str(args.frequency),
           "--connect-mode", args.connect_mode,
           "--adi-version", str(args.adi_version),
           "--host", args.host]
    if args.profile["dormant"]:
        cmd.append("--dormant")
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True)
    lines, resumed_at = [], None
    size = bin_path.stat().st_size
    timeout = max(args.flash_timeout, 300 + size // 512)
    deadline = time.monotonic() + timeout
    try:
        for line in proc.stdout:
            lines.append(line.rstrip())
            if "target running" in line:
                resumed_at = time.monotonic()
            if time.monotonic() > deadline:
                proc.kill()
                return False, f"flash timed out after {timeout}s", None
        proc.wait(timeout=30)
    except subprocess.TimeoutExpired:
        proc.kill()
        return False, "flash process did not exit", None
    return proc.returncode == 0, "\n".join(lines[-5:]), resumed_at


def inspect_one(args):
    """Attach (no reset) and classify CPU state via inspect_cpu.py.

    Returns (state, detail_line). Never raises: inspection failure
    is data, not a batch failure.
    """
    cmd = [sys.executable, str(Path(__file__).parent / "inspect_cpu.py"),
           "--host", args.host, "--target", args.target,
           "--pack", args.pack, "--frequency", str(args.frequency)]
    if args.profile["dormant"]:
        cmd.append("--dormant")
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True,
                              timeout=120)
        out = proc.stdout + proc.stderr
    except Exception as exc:
        return "inspect-fail", f"inspect_cpu error: {exc}"
    for line in out.splitlines():
        if line.startswith("CPU_STATE="):
            state = line.split()[0].split("=", 1)[1]
            return state, line
    return "inspect-fail", out.strip().splitlines()[-1:] and \
        out.strip().splitlines()[-1] or "inspect_cpu produced no output"


def write_results(results, args, t_batch, total, complete,
                  aborted_reason=""):
    """Write JSON + Markdown summary for the results so far.

    Called after every image: a full pass runs for hours, and if the
    CI job hits its timeout the summary must already exist on disk
    for the workflow's always() publish/upload steps to pick up.
    """
    elapsed = time.monotonic() - t_batch
    counts = {}
    for r in results:
        counts[r["status"]] = counts.get(r["status"], 0) + 1
    Path(args.results_json).write_text(json.dumps(
        {"context": args.context, "shard_index": args.shard_index,
         "shard_count": args.shard_count,
         "elapsed_seconds": round(elapsed), "counts": counts,
         "complete": complete, "aborted_reason": aborted_reason,
         "not_run": total - len(results), "results": results},
        indent=1))
    state = "" if complete else (
        f" **INCOMPLETE** ({len(results)}/{total} images"
        + (f", aborted: {aborted_reason}" if aborted_reason else "")
        + ")")
    lines = [f"## {args.series} deploy results "
             f"(PDID={args.pdid}, context={args.context}, "
             f"shard {args.shard_index}/{args.shard_count})", "",
             f"{len(results)} image(s) in {elapsed:.0f}s: "
             + ", ".join(f"{k}={v}" for k, v in sorted(counts.items()))
             + state,
             "", "| status | image | UART bytes | CPU state |",
             "|---|---|---|---|"]
    for r in results:
        lines.append(f"| {r['status']}{' (special)' if r['special'] else ''}"
                     f" | `{r['path']}` | {r.get('uart_bytes', '-')} "
                     f"| {r.get('cpu_state', '-')} |")
    lines += ["", "### UART output per image", ""]
    for r in results:
        lines += [f"#### {r['path']} [{r['status']}]", "```",
                  (r.get("uart") or r.get("detail") or "(no output)").strip()
                  or "(no output)", "```", ""]
    Path(args.summary_md).write_text("\n".join(lines))
    return counts, elapsed


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--artifacts-dir",
                    help="root of the downloaded firmware-artifacts tree")
    ap.add_argument("--series", default="auto",
                    choices=["auto"] + list(SERIES_PROFILES),
                    help="target series; auto (default) detects from "
                         "REG_PDID at 0x40000000 after connecting")
    ap.add_argument("--pack", default="",
                    help="CMSIS .pack path (default: download the "
                         "detected series pack dynamically)")
    ap.add_argument("--pack-dir", default=".packs",
                    help="cache directory for downloaded CMSIS packs")
    ap.add_argument("--detect-only", action="store_true",
                    help="connect, read PDID, print series profile, "
                         "download its pack, and exit")
    ap.add_argument("--context", default="llvm",
                    choices=list(CONTEXT_DIRS))
    ap.add_argument("--project-filter", default="",
                    help="only images whose path contains this text")
    ap.add_argument("--shard-index", type=int, default=0)
    ap.add_argument("--shard-count", type=int, default=1)
    ap.add_argument("--limit", type=int, default=0,
                    help="max images to test (0 = all in shard)")
    ap.add_argument("--run-seconds", type=float, default=2.0,
                    help="UART capture window after flashing each image")
    ap.add_argument("--host", default=os.environ.get("DAPLINK_HOST",
                                                     "100.67.155.22"),
                    help="DAP board tailnet address")
    ap.add_argument("--uart-port", type=int, default=1234)
    ap.add_argument("--part-number", default="",
                    help="MCU part number (e.g. M252KG6AE); "
                         "looked up in the CMSIS pack PDSC for "
                         "ROM/RAM size and FLM, overrides "
                         "--target and profile FLM/APROM size")
    ap.add_argument("--target", default="",
                    help="pyOCD target override (default: series "
                         "profile target)")
    ap.add_argument("--adi-version", type=int, default=0,
                    choices=[0, 5, 6],
                    help="target DP version: 5 = ADIv5 (never "
                         "send dormant activation), 6 = ADIv6 "
                         "(dormant activation first), 0 = auto "
                         "detect (dormant only on No ACK); "
                         "default 0")
    ap.add_argument("--frequency", type=int, default=2000000)
    ap.add_argument("--connect-mode", default="halt",
                    choices=["halt", "pre-reset", "under-reset",
                             "attach"],
                    help="fast_flash connect mode; default halt. "
                         "under-reset breaks core discovery on "
                         "M251 (core held in reset, ROM table "
                         "unreadable); power-down images are "
                         "skipped instead, and the PDID probe "
                         "falls back to under-reset to wake a "
                         "sleeping board")
    ap.add_argument("--flash-timeout", type=int, default=300)
    ap.add_argument("--results-json", default="deploy-results.json")
    ap.add_argument("--summary-md", default="deploy-summary.md")
    ap.add_argument("--include-special", action="store_true",
                    help="also flash special images (LDROM/ISP/Secure/"
                         "XOM and non-APROM-base images); default: skip "
                         "them, they can lock up the target")
    ap.add_argument("--inspect-cpu", choices=["never", "no-uart", "all"],
                    default="no-uart",
                    help="attach after the UART window and record CPU "
                         "state (fault/lockup/sleep/loop/running) via "
                         "inspect_cpu.py; default: only for no-uart")
    ap.add_argument("--max-consecutive-flash-fail", type=int, default=5,
                    help="abort after this many flash failures in a "
                         "row (target likely locked up); 0 = never abort")
    ap.add_argument("--resume", action="store_true",
                    help="resume from existing --results-json, skipping "
                         "images that already completed (non-flash-fail)")
    ap.add_argument("--defer-risky", action="store_true",
                    help="move PowerDown/Wakeup/MPU/WDT/Clock/TrustZone "
                         "images to the end of the shard")
    ap.add_argument("--subprocess-flash", action="store_true",
                    help="spawn a separate fast_flash.py subprocess per "
                         "image instead of using one persistent session")
    ap.add_argument("--list-only", action="store_true",
                    help="print the selected images and exit (no board)")
    args = ap.parse_args()

    # Resolve mDNS (.local) or hostname once up front so repeated
    # connections do not pay ~1 s Windows mDNS lookup each time.
    if args.series == "auto" or not args.list_only:
        try:
            resolved = resolve_host(args.host)
            if resolved != args.host:
                print(f"resolved {args.host} -> {resolved}", flush=True)
                args.host = resolved
        except Exception as exc:
            print(f"error: cannot resolve host {args.host}: {exc}", flush=True)
            return 1

    # Series detection: PDID decides the profile (pack, target,
    # APROM geometry, dormant). --series forces a profile for
    # offline --list-only classification; flashing always verifies
    # the board PDID matches, even when forced.
    args.pdid = "not read"
    if args.series == "auto" or not args.list_only:
        try:
            pdid, dormant_used = read_pdid(args.host,
                                          args.frequency,
                                          adi_version=args.adi_version)
        except ConnectionError as exc:
            print(f"error: {exc}", flush=True)
            return 1
        detected, profile = profile_for_pdid(pdid)
        print(f"REG_PDID=0x{pdid:08x} at 0x{REG_PDID:08x} "
              f"(dormant={'yes' if dormant_used else 'no'})",
              flush=True)
        if detected is None:
            print(f"error: unknown PDID 0x{pdid:08x}; no series "
                  "profile matches, refusing to guess-flash. "
                  "Add a SERIES_PROFILES entry for this series.",
                  flush=True)
            return 1
        print(f"detected series: {detected} ({profile['label']})",
              flush=True)
        if args.series != "auto" and args.series != detected:
            print(f"error: --series {args.series} but board PDID "
                  f"0x{pdid:08x} is {detected}; refusing to flash "
                  "the wrong series", flush=True)
            return 1
        args.series = detected
        args.profile = profile
        args.pdid = f"0x{pdid:08x}"
    else:
        args.profile = SERIES_PROFILES[args.series]
    if not args.target:
        args.target = args.profile["target"]
    if args.part_number:
        args.pack = ensure_pack(args.profile, args.pack,
                                args.pack_dir)
        from fast_flash import pdsc_devices
        want = args.part_number.upper()
        match = [d for d in pdsc_devices(args.pack)
                 if d["name"].upper() == want]
        if not match:
            print(f"error: part number {args.part_number} not "
                  f"found in PDSC of {args.pack}", flush=True)
            return 1
        d = match[0]
        args.target = want.lower()
        args.profile = dict(args.profile)
        args.profile["flm"] = d["flm"]
        args.profile["aprom_size"] = d["rom_size"]
        print(f"part {want}: ROM {d['rom_size']//1024}KB "
              f"RAM {d['ram_size']//1024}KB flm={d['flm']}",
              flush=True)
    if args.detect_only:
        args.pack = ensure_pack(args.profile, args.pack,
                                args.pack_dir)
        print(f"series={args.series} target={args.target} "
              f"flm={args.profile['flm']} pack={args.pack} "
              f"aprom=0x{args.profile['aprom_base']:08x}+"
              f"{args.profile['aprom_size'] // 1024}KB "
              f"dormant={args.profile['dormant']}", flush=True)
        return 0
    if not args.artifacts_dir:
        ap.error("--artifacts-dir is required unless --detect-only")
    if not args.list_only:
        args.pack = ensure_pack(args.profile, args.pack,
                                args.pack_dir)

    root = Path(args.artifacts_dir).resolve()
    bins = discover(root, args.context, args.project_filter)
    total_found = len(bins)
    bins = [b for i, b in enumerate(bins)
            if i % args.shard_count == args.shard_index]
    if args.defer_risky:
        bins = sorted(bins, key=lambda b: bool(RISKY_RE.search(str(b))))
    if args.limit:
        bins = bins[:args.limit]
    from fast_flash import load_image as _load
    def _is_special(b):
        try:
            return bool(special_reason(str(b.relative_to(root)),
                                       _load(str(b)), args.profile))
        except Exception:
            return True
    n_special = sum(1 for b in bins if _is_special(b))
    print(f"found {total_found} image(s) for context={args.context}"
          f"{' filter=' + args.project_filter if args.project_filter else ''}"
          f"; shard {args.shard_index}/{args.shard_count}"
          f" -> testing {len(bins)}"
          f" ({n_special} special"
          f"{' included' if args.include_special else ' skipped'})",
          flush=True)
    if args.list_only:
        from fast_flash import load_image
        n_deploy = 0
        for b in bins:
            rel = str(b.relative_to(root))
            try:
                reason = special_reason(rel, load_image(str(b)),
                                        args.profile)
            except Exception as exc:
                reason = f"hex parse failed: {exc}"
            if reason:
                tag = " [special: " if args.include_special \
                    else " [skipped-special: "
                print(rel + tag + reason + "]")
            else:
                n_deploy += 1
                print(rel)
        print(f"deployable={n_deploy} "
              f"special={len(bins) - n_deploy} total={len(bins)}")
        return 0
    if not bins:
        print("no images selected", flush=True)
        return 1

    results = []
    done_paths = set()
    if args.resume and Path(args.results_json).is_file():
        try:
            prev = json.loads(Path(args.results_json).read_text())
            for r in prev.get("results", []):
                if r.get("status") != "flash-fail":
                    results.append(r)
                    done_paths.add(r["path"])
            print(f"resuming from {args.results_json}: keeping "
                  f"{len(results)} completed image(s)", flush=True)
        except Exception as exc:
            print(f"warning: could not load {args.results_json} for "
                  f"--resume ({exc}); starting fresh", flush=True)

    # One persistent UART connection for the whole batch: reconnecting
    # per image makes the bridge replay buffered output from the
    # previous image into the next one's capture.
    uart = UartCapture(args.host, args.uart_port)
    try:
        uart.start()
    except OSError as exc:
        print(f"cannot connect to TCP2UART {args.host}:{args.uart_port}: {exc}")
        return 1

    flash_session = None
    if not args.subprocess_flash:
        from fast_flash import FlashSession
        flash_session = FlashSession(
            host=args.host,
            target=args.target,
            pack=args.pack,
            flm=args.profile["flm"],
            frequency=args.frequency,
            connect_mode=args.connect_mode,
            dormant=args.profile["dormant"],
            adi_version=args.adi_version,
        )

    t_batch = time.monotonic()
    consecutive_flash_fail = 0
    aborted_reason = ""

    def record(rec):
        results.append(rec)
        write_results(results, args, t_batch, len(bins),
                      complete=False)

    in_gha = os.environ.get("GITHUB_ACTIONS") == "true"
    group_open = False

    def close_group():
        nonlocal group_open
        if group_open:
            print("::endgroup::", flush=True)
            group_open = False

    try:
      for idx, bin_path in enumerate(bins, 1):
        rel = str(bin_path.relative_to(root))
        if rel in done_paths:
            print(f"📄[{idx}/{len(bins)}] {rel} [resumed: already done]",
                  flush=True)
            continue
        # Intel HEX text is ~2.8x the image; size/span come from
        # the parsed segments, not the file size.
        segments = []
        parse_error = None
        try:
            from fast_flash import load_image
            segments = load_image(str(bin_path))
            size = sum(len(d) for _, d in segments)
            span = (segments[-1][0] + len(segments[-1][1])
                    - segments[0][0])
        except Exception as exc:
            size, span = 0, args.profile["aprom_size"] + 1
            parse_error = exc
        reason = special_reason(rel, segments, args.profile)
        special = bool(reason)
        title = (f"📄[{idx}/{len(bins)}] {rel} ({size} bytes"
                 f"{', special image' if special else ''})")
        if in_gha:
            print(f"::group::{title}", flush=True)
            group_open = True
        else:
            print(f"\n{title}", flush=True)
        if parse_error is not None:
            print(f"--- hex parse failed: {parse_error}", flush=True)
        rec = {"path": rel, "size": size, "special": special}
        if special and not args.include_special:
            rec.update(status="skipped-special",
                       detail=f"{reason}; skipped by default, use "
                              "--include-special to flash")
            print(f"--- skipped-special: {rec['detail']}", flush=True)
            record(rec)
            close_group()
            continue
        if size == 0 or span > args.profile["aprom_size"]:
            rec.update(status="skipped",
                       detail=f"image span {span} outside APROM "
                              f"{args.profile['aprom_size'] // 1024} KB")
            msg = f"Warning: image over size, skipped: {rec['detail']}"
            if not os.environ.get("NO_COLOR") and sys.stdout.isatty():
                print(f"\033[33m{msg}\033[0m", flush=True)
            else:
                print(msg, flush=True)
            record(rec)
            close_group()
            continue

        t_flash = time.monotonic()
        # Allow headroom for large images over high-latency Tailscale DERP
        # (~235 ms RTT on small-SRAM targets like M251 207 KB SPII2S).
        img_timeout = max(args.flash_timeout, 300 + (size * 6) // 1024)
        if flash_session is not None:
            ok, tail, resumed_at = flash_session.flash_image(
                segments, size, timeout=img_timeout)
        else:
            ok, tail, resumed_at = flash_one_subprocess(bin_path, args)
        rec["flash_seconds"] = round(time.monotonic() - t_flash, 1)
        if not ok:
            rec.update(status="flash-fail", detail=tail)
            print(f"--- flash-fail after {rec['flash_seconds']}s\n{tail}",
                  flush=True)
            record(rec)
            consecutive_flash_fail += 1
            if (args.max_consecutive_flash_fail
                    and consecutive_flash_fail
                    >= args.max_consecutive_flash_fail):
                aborted_reason = (
                    f"{consecutive_flash_fail} consecutive flash "
                    "failures; target likely locked up, remaining "
                    "images not attempted")
                print(f"--- aborting batch: {aborted_reason}",
                      flush=True)
                close_group()
                break
            close_group()
            continue
        consecutive_flash_fail = 0
        # Keep UART from just before the target was resumed (boot
        # print can precede fast_flash exit by seconds while the
        # session closes over a high-latency link), then run the
        # full window.
        cutoff = (resumed_at - 0.5) if resumed_at else t_flash
        time.sleep(args.run_seconds)
        data = uart.bytes_since(cutoff)
        if not data.strip():
            # Bridge/link delivery can lag the print; short grace.
            time.sleep(5.0)
            data = uart.bytes_since(cutoff)
        text = data.decode(errors="replace")
        rec["uart_bytes"] = len(data)
        rec["uart"] = text
        rec["status"] = "ok" if data.strip() else "no-uart"
        print(f"--- UART ({len(data)} bytes, {args.run_seconds:.0f}s window)"
              f" [{rec['status']}]:", flush=True)
        print(text if text.strip() else "(no output)", flush=True)
        if args.inspect_cpu == "all" or \
                (args.inspect_cpu == "no-uart"
                 and rec["status"] == "no-uart"):
            if flash_session is not None:
                cpu_state, cpu_detail = flash_session.inspect_cpu()
            else:
                cpu_state, cpu_detail = inspect_one(args)
            rec["cpu_state"] = cpu_state
            rec["cpu_detail"] = cpu_detail
            if rec["status"] == "no-uart":
                # Refine: no-uart-fault / -lockup / -sleep / -loop /
                # -running / -halted / -inspect-fail
                rec["status"] = f"no-uart-{cpu_state}"
            hardfault = ("vectactive=3" in cpu_detail
                         or cpu_state in ("fault", "lockup"))
            if hardfault and not os.environ.get("NO_COLOR") \
                    and sys.stdout.isatty():
                print(f"\033[31m--- CPU HARDFAULT: "
                      f"{cpu_detail}\033[0m", flush=True)
            else:
                print(f"--- CPU: {cpu_detail}", flush=True)
        record(rec)
        close_group()
    finally:
        close_group()
        if flash_session is not None:
            flash_session.close()
        uart.close()
    counts, elapsed = write_results(
        results, args, t_batch, len(bins),
        complete=not aborted_reason, aborted_reason=aborted_reason)
    print(f"\n=== batch {'aborted' if aborted_reason else 'done'}: "
          f"{len(results)}/{len(bins)} image(s) in {elapsed:.0f}s; "
          + ", ".join(f"{k}={v}" for k, v in sorted(counts.items()))
          + (f"; {aborted_reason}" if aborted_reason else ""),
          flush=True)
    print(f"wrote {args.results_json} and {args.summary_md}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
