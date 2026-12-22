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

  1. print ``=== <path> ===``
  2. flash it with fast_flash.py (Intel HEX segment addresses)
     through the Wi-Fi DAPLink board
  3. capture the target UART (TCP2UART, port 1234) for up to
     --run-seconds (default 5) after flashing; the target is reset
     and resumed by fast_flash, so this is its boot/run output
  4. print the UART output, classify the result, move to the next

One failure never stops the batch, but --max-consecutive-flash-fail
(default 5) aborts it: that many flash failures in a row almost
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
      [--shard-index 0 --shard-count 4] [--limit N] [--run-seconds 5] \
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

    Flow (dormant activation only when the DP proves dormant):
      1. hold nRESET (a previous power-down image must not run)
      2. line reset + JTAG-to-SWD 0xE79E + line reset + idle
      3. read DPIDR: ACK OK/WAIT/FAULT = ADIv5 or awake ADIv6,
         send nothing more; No ACK = dormant state
      4. only on No ACK: dormant activation (JTAG-to-dormant,
         Selection Alert, 0x1A, line reset, idle), read DPIDR
      5. power DP: CTRL/STAT CSYSPWRUPREQ|CDBGPWRUPREQ, poll
         CSYSPWRUPACK|CDBGPWRUPACK until both set (DP ready)
      6. clear sticky errors (ABORT), SELECT AP0, MEM-AP
         CSW/TAR/DRW read REG_PDID
      7. release nRESET
    Returns (pdid, dormant_used). Raises ConnectionError.
    """
    import struct as _struct
    from elaphurelink_pyocd import ElaphureLinkInterface
    ACK_OK = 0b001
    iface = ElaphureLinkInterface(host)
    try:
        _probe_log(f"connect {host} adi_version={adi_version}")
        iface.open()
        iface.raw_command(bytes([0x02, 0x01]))  # DAP_Connect SWD
        iface.raw_command(bytes([0x11])
                          + _struct.pack("<I", frequency))
        _probe_log("assert nRESET (hold during probe)")
        iface.raw_command(bytes([0x10, 0x00, 0x80])
                          + _struct.pack("<I", 10000))
        try:
            _probe_log("line reset + JTAG-to-SWD 0xE79E")
            for length, bits in [(51, 0xFFFFFFFFFFFFFF),
                                 (16, 0xE79E),
                                 (51, 0xFFFFFFFFFFFFFF), (8, 0)]:
                iface.raw_command(_swj_packet(length, bits))
            if adi_version == 6:
                _probe_log("ADIv6: dormant activation", "33")
                # unconditionally, no 0xE79E probe first.
                for length, bits in [
                        (51, 0xFFFFFFFFFFFFFF),
                        (39, 0x33BBBBBA),
                        (136, 0x19BC0EA2E3DDAFE986852D956209F392FF),
                        (12, 0x01A0),
                        (51, 0xFFFFFFFFFFFFFF), (2, 0)]:
                    iface.raw_command(_swj_packet(length, bits))
                ack, dpidr = _dap_transfer(iface, 0x02)
                if ack != ACK_OK:
                    raise ConnectionError(
                        f"DPIDR read after dormant activation "
                        f"ACK={ack}")
                dormant = True
                print(f"DPIDR=0x{dpidr:08x} dormant=True "
                      "(--adi-version 6)", flush=True)
            else:
                ack, dpidr = _dap_transfer(iface, 0x02)
                dormant = False
                _probe_log(f"DPIDR read ack={ack} "
                           f"dpidr={dpidr and hex(dpidr)}",
                           "32" if ack == ACK_OK else "33")
            if adi_version == 5 and ack != ACK_OK:
                raise ConnectionError(
                    f"DPIDR read ACK={ack} (--adi-version 5, "
                    "no dormant activation sent)")
            if adi_version == 0 and ack != ACK_OK:
                # No ACK (or WAIT/FAULT with no data): try dormant
                # activation once. WAIT/FAULT with ACK bits present
                # means a live DP; only No ACK (ack==0) is dormant.
                if ack != 0:
                    raise ConnectionError(
                        f"DPIDR read ACK={ack:#b}, not dormant")
                dormant = True
                _probe_log("No ACK: dormant state, "
                           "dormant activation", "33")
                for length, bits in [
                        (51, 0xFFFFFFFFFFFFFF),
                        (39, 0x33BBBBBA),
                        (136, 0x19BC0EA2E3DDAFE986852D956209F392FF),
                        (12, 0x01A0),
                        (51, 0xFFFFFFFFFFFFFF), (2, 0)]:
                    iface.raw_command(_swj_packet(length, bits))
                ack, dpidr = _dap_transfer(iface, 0x02)
                if ack != ACK_OK:
                    raise ConnectionError(
                        f"DPIDR read after dormant activation "
                        f"ACK={ack}")
            _probe_log(f"DPIDR=0x{dpidr:08x} "
                       f"dormant={dormant}", "32")
            _probe_log("ABORT clear sticky errors")
            _dap_transfer(iface, 0x00, 0x1E)
            _probe_log("CTRL/STAT power-up request, "
                       "poll DP ready")
            ack, _ = _dap_transfer(iface, 0x04, 0x50000000)
            if ack != ACK_OK:
                raise ConnectionError(
                    f"CTRL/STAT write ACK={ack}")
            ready = False
            for _ in range(50):
                ack, ctrl = _dap_transfer(iface, 0x06)
                if ack == ACK_OK and ctrl is not None and \
                        (ctrl & 0xA0000000) == 0xA0000000:
                    ready = True
                    break
                time.sleep(0.01)
            if not ready:
                raise ConnectionError(
                    "DP power-up ACKs never set (DP not ready)")
            _probe_log("DP ready", "32")
            _probe_log("SELECT AP0, MEM-AP read PDID")
            _dap_transfer(iface, 0x08, 0x00000000)
            ack, _ = _dap_transfer(iface, 0x01, 0x23000052)
            if ack != ACK_OK:
                raise ConnectionError(f"AP CSW write ACK={ack}")
            _dap_transfer(iface, 0x05, REG_PDID)       # TAR
            ack, pdid = _dap_transfer(iface, 0x0F)     # DRW read
            if ack != ACK_OK or pdid is None:
                raise ConnectionError(f"AP DRW read ACK={ack}")
            # Posted read: second DRW read returns the value on
            # some APs; if first looks like garbage, read again.
            ack2, pdid2 = _dap_transfer(iface, 0x0F)
            if ack2 == ACK_OK and pdid2 is not None and \
                    profile_for_pdid(pdid)[0] is None and \
                    profile_for_pdid(pdid2)[0] is not None:
                pdid = pdid2
            _probe_log(f"PDID=0x{pdid:08x}", "32")
            return pdid, dormant
        finally:
            _probe_log("release nRESET")
            try:
                iface.raw_command(bytes([0x10, 0x80, 0x80])
                                  + _struct.pack("<I", 0))
            except Exception:
                pass
    finally:
        try:
            iface.close()
        except Exception:
            pass


def read_pdid(host, frequency=2000000, attempts=2,
              adi_version=0):
    """Read REG_PDID through a generic Cortex-M session (no pack).

    Tries a plain ADIv5-style connect first, then ADIv6 dormant
    activation: a live DP must not get a second dormant activation
    (it knocks it back to dormant), while a dormant DP simply does
    not ACK the plain attempt. SWD clock stays fixed; no downshift.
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
    last_exc = None
    # attach first; under-reset last: a previous power-down image
    # sleeps the SWD port, only holding nRESET keeps it from
    # running before the probe connects.
    for dormant, connect_mode in ((False, "attach"),
                                  (True, "attach"),
                                  (False, "under-reset"),
                                  (True, "under-reset")):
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


def special_reason(rel, segments, profile):
    """Why an image is not a standalone APROM program, or ''.

    Path names alone miss cases (ISP images live under SampleCode/ISP
    but link at LDROM 0x00100000), so segment addresses decide: a
    standalone APROM image starts at 0x00000000 and stays inside
    APROM. MultiBoot Boot1-3 (APROM offsets) and LDROM/ISP images
    fail the start-address test.
    """
    if SPECIAL_RE.search(rel):
        return "special image path (LDROM/ISP/Secure/XOM/...)"
    if POWERDOWN_RE.search(rel):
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

    def start(self):
        if os.environ.get("DAPLINK_TUNNEL_PROXY") == "1":
            from elaphurelink_pyocd import _connect_via_tunnel
            self.sock = _connect_via_tunnel(self.host, self.port, 15.0)
        else:
            self.sock = socket.create_connection((self.host, self.port), 15.0)
        self.sock.settimeout(0.5)
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while not self.stop.is_set():
            try:
                data = self.sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break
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


def flash_one(bin_path, args):
    cmd = [sys.executable, str(Path(__file__).parent / "fast_flash.py"),
           str(bin_path),
           "--target", args.target,
           "--pack", args.pack,
           "--flm", args.profile["flm"],
           "--frequency", str(args.frequency),
           "--connect-mode", args.connect_mode,
           "--host", args.host]
    if args.profile["dormant"]:
        cmd.append("--dormant")
    # Stream output so we know when fast_flash reset+resumed the
    # target ("programmed, verified, target running"): UART bytes
    # before that belong to the previous image, which keeps running
    # until the debug session halts it well into the flash.
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True)
    lines, resumed_at = [], None
    deadline = time.monotonic() + args.flash_timeout
    try:
        for line in proc.stdout:
            lines.append(line.rstrip())
            if "target running" in line:
                resumed_at = time.monotonic()
            if time.monotonic() > deadline:
                proc.kill()
                return False, f"flash timed out after {args.flash_timeout}s", None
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
    ap.add_argument("--run-seconds", type=float, default=5.0,
                    help="UART capture window after flashing each image")
    ap.add_argument("--host", default=os.environ.get("DAPLINK_HOST",
                                                     "100.67.155.22"),
                    help="DAP board tailnet address")
    ap.add_argument("--uart-port", type=int, default=1234)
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
    ap.add_argument("--list-only", action="store_true",
                    help="print the selected images and exit (no board)")
    args = ap.parse_args()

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
    # One persistent UART connection for the whole batch: reconnecting
    # per image makes the bridge replay buffered output from the
    # previous image into the next one's capture.
    uart = UartCapture(args.host, args.uart_port)
    try:
        uart.start()
    except OSError as exc:
        print(f"cannot connect to TCP2UART {args.host}:{args.uart_port}: {exc}")
        return 1
    t_batch = time.monotonic()
    consecutive_flash_fail = 0
    aborted_reason = ""

    def record(rec):
        results.append(rec)
        write_results(results, args, t_batch, len(bins),
                      complete=False)

    for idx, bin_path in enumerate(bins, 1):
        rel = str(bin_path.relative_to(root))
        # Intel HEX text is ~2.8x the image; size/span come from
        # the parsed segments, not the file size.
        segments = []
        try:
            from fast_flash import load_image
            segments = load_image(str(bin_path))
            size = sum(len(d) for _, d in segments)
            span = (segments[-1][0] + len(segments[-1][1])
                    - segments[0][0])
        except Exception as exc:
            size, span = 0, args.profile["aprom_size"] + 1
            print(f"--- hex parse failed: {exc}", flush=True)
        reason = special_reason(rel, segments, args.profile)
        special = bool(reason)
        print(f"\n=== [{idx}/{len(bins)}] {rel} ({size} bytes"
              f"{', special image' if special else ''}) ===", flush=True)
        rec = {"path": rel, "size": size, "special": special}
        if special and not args.include_special:
            rec.update(status="skipped-special",
                       detail=f"{reason}; skipped by default, use "
                              "--include-special to flash")
            print(f"--- skipped-special: {rec['detail']}", flush=True)
            record(rec)
            continue
        if size == 0 or span > args.profile["aprom_size"]:
            rec.update(status="skipped",
                       detail=f"image span {span} outside APROM "
                              f"{args.profile['aprom_size'] // 1024} KB")
            print(f"--- skipped: {rec['detail']}", flush=True)
            record(rec)
            continue

        t_flash = time.monotonic()
        ok, tail, resumed_at = flash_one(bin_path, args)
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
                break
            continue
        consecutive_flash_fail = 0
        # Keep UART from just before the target was resumed (boot
        # print can precede fast_flash exit by seconds while the
        # session closes over a high-latency link), then run the
        # full window.
        cutoff = (resumed_at - 2.0) if resumed_at else t_flash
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
            cpu_state, cpu_detail = inspect_one(args)
            rec["cpu_state"] = cpu_state
            rec["cpu_detail"] = cpu_detail
            if rec["status"] == "no-uart":
                # Refine: no-uart-fault / -lockup / -sleep / -loop /
                # -running / -halted / -inspect-fail
                rec["status"] = f"no-uart-{cpu_state}"
            print(f"--- CPU: {cpu_detail}", flush=True)
        record(rec)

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
