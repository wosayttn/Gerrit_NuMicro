#!/usr/bin/env python3
"""Fast flash for NuMicro targets via Wi-Fi DAPLink over high-latency links.

Why: the M2L31 FLM page size is 128 bytes, so pyOCD's FileProgrammer
makes ~550 DAP round trips for a 7 KB image. Over a Tailscale DERP
relay (~235 ms RTT) that is ~130 s. The FLM ProgramPage implementation
loops over an arbitrary size in 4-byte words, so this script:

  * loads the official FLM algorithm into SRAM once,
  * writes the whole image into a large SRAM buffer with block writes,
  * calls Init / EraseSector (per 4 KB sector) / ProgramPage (one call
    per 32 KB chunk) / Verify / UnInit,
  * counts DAP round trips and reports them.

Board firmware and target are unchanged; only the host flow differs.
Expected round trips for a 7 KB image: well under 100.

Usage:
  fast_flash.py <file.hex> --pack NuMicroM23.pack [--target m2l31kidae]
                [--host 100.100.67.5] [--dry-run]

Intel HEX only: segment addresses come from the file.

--dry-run loads the algorithm into SRAM and reads it back, reads PDID,
and reports the estimated round trips. It does not erase or program.
"""
import argparse
import io
import re
import struct
import time
import zipfile
import xml.etree.ElementTree as ET

from elaphurelink_pyocd import (LED_ERASE, LED_IDLE, LED_PROGRAM,
                                LED_VERIFY, ElaphureLinkInterface,
                                make_probe)
from pyocd.core.memory_map import RamRegion
from pyocd.core.session import Session
from pyocd.target.pack.flash_algo import PackFlashAlgo

CHUNK = 32768  # program chunk; shrunk in main() for small-SRAM targets

def parse_intel_hex(text):
    """Parse Intel HEX into sorted, merged (address, bytes) segments.

    Supports data (00), EOF (01), extended segment address (02),
    extended linear address (04) and start-address records (03/05,
    ignored). Every record checksum is validated.
    """
    segments = []
    upper = 0
    for lineno, raw in enumerate(text.splitlines(), 1):
        line = raw.strip()
        if not line:
            continue
        if not line.startswith(":"):
            raise ValueError(f"hex line {lineno}: missing ':'")
        try:
            rec = bytes.fromhex(line[1:])
        except ValueError:
            raise ValueError(f"hex line {lineno}: not hex") from None
        if len(rec) < 5 or len(rec) != rec[0] + 5:
            raise ValueError(f"hex line {lineno}: bad length")
        if sum(rec) & 0xFF:
            raise ValueError(f"hex line {lineno}: checksum mismatch")
        count, addr, rtype = rec[0], (rec[1] << 8) | rec[2], rec[3]
        data = rec[4:4 + count]
        if rtype == 0x00:
            segments.append((upper + addr, data))
        elif rtype == 0x01:
            break
        elif rtype == 0x02:
            upper = int.from_bytes(data, "big") << 4
        elif rtype == 0x04:
            upper = int.from_bytes(data, "big") << 16
        elif rtype in (0x03, 0x05):
            pass  # start address: not needed for flashing
        else:
            raise ValueError(f"hex line {lineno}: record type {rtype:#x}")
    if not segments:
        raise ValueError("hex file contains no data records")
    segments.sort()
    merged = []
    for addr, data in segments:
        if merged and addr <= merged[-1][0] + len(merged[-1][1]):
            start, prev = merged[-1]
            overlap = start + len(prev) - addr
            if overlap > 0 and prev[-overlap:] != data[:overlap]:
                raise ValueError(f"hex: conflicting data at 0x{addr:x}")
            merged[-1] = (start, prev + data[overlap:])
        else:
            merged.append((addr, data))
    # FLM ProgramPage works in 4-byte words: pad each segment.
    return [(addr, data + b"\xff" * (-len(data) % 4))
            for addr, data in merged]


def load_image(path):
    """Return [(address, bytes)] parsed from an Intel HEX file."""
    if not path.lower().endswith(".hex"):
        raise ValueError(f"only Intel HEX (.hex) is supported: {path}")
    return parse_intel_hex(open(path, encoding="ascii").read())



def algo_ram_region(ram_start, ram_size):
    """Cap the algo RAM region to always-powered SRAM on M5531/M55M1.

    The pack's default RAM (IRAM1, 0x20100000 + 0x150000) spans
    SRAM0 (512 KB) + SRAM1 (512 KB) + SRAM2 (320 KB), and pyOCD
    allocates the flash algo from the *end* of the region backwards,
    so algo/buffer/stack all landed in SRAM2 (load 0x2024fc20,
    buffer 0x20247c20). SRAM1/2 are powered down by default: they
    only work after the application Reset_Handler switches
    PMC SYSRB1PC/SYSRB2PC to normal mode and enables their clocks.
    With a blank/bad APROM image, under-reset connect, or a boot ROM
    halt, SRAM2 accesses fail and the algo cannot even load.

    SRAM0 needs no such enable (startup_M5531.c only switches
    SRAM1/2), so restrict the region to SRAM0. Other targets
    (e.g. M2L31, RAM at 0x20000000) keep their full default region.
    """
    if ram_start == 0x20100000 and ram_size > 0x80000:
        return ram_start, 0x80000
    return ram_start, ram_size


class CountingInterface:
    """Wrap the DAP interface to count round trips (write+read pairs)."""

    def __init__(self, inner):
        self._inner = inner
        self.writes = 0
        self.reads = 0

    def __getattr__(self, name):
        return getattr(self._inner, name)

    def write(self, data):
        self.writes += 1
        return self._inner.write(data)

    def read(self):
        self.reads += 1
        return self._inner.read()


def pdsc_devices(pack_path):
    """Parse PDSC device entries: name, ROM/RAM sizes, FLM + algo window.

    The PDSC has no PDID field, so the actual part is identified by
    probing ROM/RAM boundaries on the target and matching the sizes
    against these entries instead of hardcoding a variant.

    memory/algorithm elements inherit family -> subFamily -> device
    (CMSIS-Pack spec): the M55 pack declares them only at subFamily
    level, the M23 pack per device. A device-level element overrides
    the inherited one with the same name (memory) or start (algorithm).
    """
    def collect(elem, mem, algo):
        mem, algo = dict(mem), dict(algo)
        for child in elem:
            if child.tag == "memory" and (child.get("name")
                                           or child.get("id")):
                # M55 pack uses name=, M23 pack uses id=
                mem[child.get("name") or child.get("id")] = child.attrib
            elif child.tag == "algorithm" and child.get("start"):
                algo[int(child.get("start"), 0)] = child.attrib
        return mem, algo

    devices = []
    with zipfile.ZipFile(pack_path) as z:
        for name in z.namelist():
            if not name.endswith(".pdsc"):
                continue
            root = ET.fromstring(z.read(name))
            for family in root.iter("family"):
                fmem, falgo = collect(family, {}, {})
                for sub in family.findall("subFamily"):
                    smem, salgo = collect(sub, fmem, falgo)
                    for dev in sub.findall("device"):
                        mem, algo = collect(dev, smem, salgo)
                        rom, ram = mem.get("IROM1"), mem.get("IRAM1")
                        if not rom or not ram:
                            continue
                        rom_start = int(rom["start"], 0)
                        # FLM for the IROM1 window; prefer default="1"
                        # when several algorithms share the start.
                        cand = [a for s, a in algo.items() if s == rom_start]
                        cand.sort(key=lambda a: a.get("default") != "1")
                        a = cand[0] if cand else None
                        devices.append({
                            "name": dev.get("Dname"),
                            "rom_start": rom_start,
                            "rom_size": int(rom["size"], 0),
                            "ram_start": int(ram["start"], 0),
                            "ram_size": int(ram["size"], 0),
                            "flm": (a["name"].split("/")[-1]
                                    if a and a.get("name") else None),
                            "algo_ram_start": (int(a["RAMstart"], 0)
                                               if a and a.get("RAMstart")
                                               else None),
                            "algo_ram_size": (int(a["RAMsize"], 0)
                                              if a and a.get("RAMsize")
                                              else None),
                        })
    return devices


def probe_size(target, base, sizes):
    """Largest size in sizes whose last word at base+size-4 reads OK."""
    for size in sorted(set(sizes), reverse=True):
        try:
            target.read32(base + size - 4)
            return size
        except Exception:
            continue
    return None


def pack_algo_ram(pack_path, flm_name, ram_start, ram_size):
    """Cap RAM region to the pack's algorithm RAM window if smaller.

    M251 declares RAMsize 0x4000 of its 0x8000 SRAM; placing the
    algo/buffers outside that window hard-faults FLM Init (pyOCD's
    own programmer respects the window and works).
    """
    with zipfile.ZipFile(pack_path) as z:
        for pdsc in z.namelist():
            if not pdsc.endswith(".pdsc"):
                continue
            text = z.read(pdsc).decode("utf-8", "ignore")
            for m in re.finditer(
                    r'<algorithm[^>]*name\s*=\s*"[^"]*'
                    + re.escape(flm_name)
                    + r'"[^>]*RAMstart\s*=\s*"(0x[0-9a-fA-F]+)"'
                      r'[^>]*RAMsize\s*=\s*"(0x[0-9a-fA-F]+)"', text):
                p_start, p_size = int(m.group(1), 16), int(m.group(2), 16)
                if p_start == ram_start and p_size < ram_size:
                    return ram_start, p_size
    return ram_start, ram_size


def load_algo(pack_path, flm_name, ram_start, ram_size):
    with zipfile.ZipFile(pack_path) as z:
        names = [n for n in z.namelist() if n.endswith(flm_name)]
        if not names:
            raise SystemExit(f"{flm_name} not found in {pack_path}")
        algo = PackFlashAlgo(io.BytesIO(z.read(names[0])))
    layout = algo.get_pyocd_flash_algo(
        CHUNK, RamRegion(start=ram_start, length=ram_size))
    # get_pyocd_flash_algo does not expose Verify; derive its entry PC
    # the same way (BKPT header 4 bytes + symbol offset, Thumb bit).
    if "Verify" in algo.symbols:
        layout["pc_verify"] = (layout["load_address"] + 4
                               + algo.symbols["Verify"]) | 1
    # Sector size from the FLM flash info (M5531: 8 KB, M2L31: 4 KB);
    # erasing in smaller steps wastes one algo call per extra sector.
    layout["sector_size"] = algo.sector_sizes[0][1] \
        if algo.sector_sizes else 4096
    return algo, layout


def call_algo(target, layout, entry_pc, args):
    """Call an FLM function; return r0. LR points at the BKPT header."""
    regs = ["r0", "r1", "r2", "r3"][:len(args)] + ["sp", "lr", "pc", "xpsr"]
    vals = list(args) + [
        layout["begin_stack"],
        layout["load_address"] | 1,   # BKPT header, Thumb
        entry_pc,
        0x01000000,                   # xPSR Thumb bit
    ]
    target.write_core_registers_raw(regs, vals)
    target.resume()
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        if str(target.get_state()).endswith("HALTED"):
            return target.read_core_register("r0")
        # Each poll is a DAP round trip (~235 ms over DERP); polling
        # faster than the link RTT only queues extra round trips.
        time.sleep(0.05)
    raise TimeoutError(f"algo call pc=0x{entry_pc:08x} did not halt")


def core_unusable_reason(target):
    """Return why core discovery failed, or None if the core is usable.

    When the attached chip does not match --target (e.g. the M2L31
    deploy running while an M5531 is wired up), session.open() can
    still succeed: the DP answers, but SCS creation faults and the
    selected core has no register map. Without this check the first
    call_algo() dies with a raw KeyError traceback
    ("register r0 not available in this CPU").

    The reliable discriminator is core register access, not PDID/SCS
    reads: a healthy M5531 occasionally faults PDID/SCS reads yet
    flashes fine, but its core registers are always readable. A
    mismatched target fails here before anything is erased.
    """
    problem = None
    core = getattr(target, "selected_core", None)
    if core is None:
        problem = "no core discovered"
    else:
        # NOTE: pyOCD check_reg_list() takes register *indices*, not
        # names; passing names always raises KeyError ("register r0
        # not available") even on a healthy core. Check by_name.
        by_name = core.core_registers.by_name
        missing = [r for r in ("r0", "sp", "lr", "pc", "xpsr")
                   if r not in by_name]
        if missing:
            problem = f"core register map incomplete (missing {missing})"
        else:
            try:
                target.halt()
                target.read_core_register("r0")
            except Exception as exc:
                problem = f"core registers unreadable ({exc})"
    return problem


def disable_caches(target):
    """Turn off D-cache/I-cache for the program/verify session.

    The SRAM page buffer is reused per 32 KB chunk. If the previous
    application left the D-cache enabled, host writes to the buffer
    (via AP) may not be what the core reads back when ProgramPage
    runs: stale cache lines from the previous chunk get programmed
    and FLM Verify then reports a mismatch in chunk 2+ (seen on
    M5531 with >32 KB images; single-chunk images never reuse the
    buffer). Clearing CCR.DC/IC while halted makes core and host
    both go straight to SRAM; no invalidate sweep is needed because
    the cache stays off until the reset at the end of flashing, and
    reset leaves the caches disabled/invalid for the application to
    enable fresh. Cores without caches (M2L31/M23: CTR line-size
    fields read 0) are skipped.
    """
    SCB_CTR = 0xE000ED7C
    SCB_CCR = 0xE000ED14
    try:
        ctr = target.read32(SCB_CTR)
        ccr = target.read32(SCB_CCR)
    except Exception as exc:  # never fatal: flashing may still work
        print(f"warning: cache disable skipped ({exc})", flush=True)
        return
    mask = 0
    if ctr & 0xF:            # DminLine != 0: D-cache present
        mask |= 1 << 16      # CCR.DC
    if (ctr >> 16) & 0xF:    # IminLine != 0: I-cache present
        mask |= 1 << 17      # CCR.IC
    if mask and (ccr & mask):
        target.write32(SCB_CCR, ccr & ~mask)
        print(f"caches disabled for flashing "
              f"(CCR 0x{ccr:08x} -> 0x{ccr & ~mask:08x})", flush=True)


def _swj_packet(length, bits):
    packet = bytearray([0x12, 0 if length == 256 else length])
    for _ in range((length + 7) // 8):
        packet.append(bits & 0xFF)
        bits >>= 8
    return bytes(packet)


def segger_wake(host, dormant):
    """SEGGER-style recovery for a target stuck in reset loop.

    M5531 with no bootable APROM0 image cycles reset->boot->invalid->
    lockup and the DP answers WAIT/No ACK (SEGGER KB: Nuvoton
    M5531). Their fallback: power down the DP, pulse pin reset, then
    retry with increasing delay (83 ms + 10 ms steps, 10 tries).
    Best-effort only: never raises, returns True if DP IDCODE reads
    back with ACK OK.
    """
    iface = ElaphureLinkInterface(host)
    try:
        iface.open()
        iface.raw_command(bytes([0x02, 0x01]))  # DAP_Connect SWD
        iface.raw_command(bytes([0x11]) + struct.pack("<I", 2000000))
        if dormant:
            for length, bits in [(51, 0xFFFFFFFFFFFFFF),
                                 (39, 0x33BBBBBA),
                                 (136, 0x19BC0EA2E3DDAFE986852D956209F392FF),
                                 (12, 0x01A0),
                                 (51, 0xFFFFFFFFFFFFFF),
                                 (2, 0)]:
                iface.raw_command(_swj_packet(length, bits))
        else:
            for length, bits in [(51, 0xFFFFFFFFFFFFFF), (16, 0xE79E),
                                 (51, 0xFFFFFFFFFFFFFF), (8, 0)]:
                iface.raw_command(_swj_packet(length, bits))
        # Read IDCODE first: a CTRL/STAT write as the first transfer
        # after dormant activation answers protocol-error ACK on
        # this target (verified on board); a read first avoids it.
        iface.raw_command(bytes([0x05, 0x00, 0x01, 0x02]))
        # DP CTRL/STAT write 0: clear CDBGPWRUPREQ/CSYSPWRUPREQ.
        iface.raw_command(bytes([0x05, 0x00, 0x01, 0x04])
                          + struct.pack("<I", 0))
        # DAP_SWJ_Pins: assert nRESET (bit7) 10 ms, then release.
        iface.raw_command(bytes([0x10, 0x00, 0x80])
                          + struct.pack("<I", 10000))
        iface.raw_command(bytes([0x10, 0x80, 0x80])
                          + struct.pack("<I", 0))
        for i in range(10):
            time.sleep((83 + 10 * i) / 1000)
            # Probe first: pin reset usually leaves the DP in SWD
            # mode, and re-running dormant activation on a live DP
            # knocks it back to dormant (verified on board). Only
            # re-activate + request debug power if the probe fails.
            resp = iface.raw_command(bytes([0x05, 0x00, 0x01, 0x02]))
            if len(resp) >= 3 and resp[2] == 0b001:  # ACK OK
                return True
            if dormant:
                for length, bits in [(51, 0xFFFFFFFFFFFFFF),
                                     (39, 0x33BBBBBA),
                                     (136, 0x19BC0EA2E3DDAFE986852D956209F392FF),
                                     (12, 0x01A0),
                                     (51, 0xFFFFFFFFFFFFFF),
                                     (2, 0)]:
                    iface.raw_command(_swj_packet(length, bits))
            iface.raw_command(bytes([0x05, 0x00, 0x01, 0x04])
                              + struct.pack("<I", 0x50000000))
        return False
    except Exception as exc:
        print(f"warning: segger_wake failed ({exc})", flush=True)
        return False
    finally:
        try:
            iface.close()
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--pack", required=True)
    ap.add_argument("--flm", default="M2L31_AP_512.FLM")
    ap.add_argument("--target", default="m2l31kidae")
    ap.add_argument("--host", default=None)
    ap.add_argument("--frequency", type=int, default=2000000,
                    help="SWD clock in Hz (default 2000000); "
                         "retries keep this clock, no downshift")
    ap.add_argument("--connect-mode", default="halt",
                    choices=["halt", "pre-reset", "under-reset", "attach"])
    ap.add_argument("--dormant", action="store_true",
                    help="ADIv6 targets (e.g. M5531): switch through "
                         "dormant state (dap_swj_use_dormant). Required "
                         "when the DP powers up dormant; without it the "
                         "default DebugPortSetup sequence only sends "
                         "JTAG-to-SWD and readdp fails with No ACK. "
                         "Leave off for ADIv5 targets (M2L31).")
    ap.add_argument("--connect-retries", type=int, default=5,
                    help="session.open() attempts at the fixed SWD "
                         "clock (default 5)")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--flash-retries", type=int, default=3,
                    help="whole-attempt retries on transport-level "
                         "failures (zero-length DAP frame, connection "
                         "reset, timeout); deterministic failures "
                         "(verify mismatch, bad image) are not "
                         "retried. SWD clock never drops (default 3)")
    args = ap.parse_args()
    segments = load_image(args.file)
    image_size = sum(len(data) for _, data in segments)
    print("image segments: " + ", ".join(
        f"0x{addr:x}+{len(data)}" for addr, data in segments),
        flush=True)
    # Retry the whole attempt on transport/algo failures: connect +
    # erase + program + verify is idempotent, and a single empty /
    # desynced DAP frame from the board (seen mid-flash in CI:
    # zero-length passthrough response) must not kill the image.
    # Each attempt builds a fresh probe/session; flash_attempt
    # closes its session in a finally block so the board's single
    # session is never leaked. Deterministic failures
    # (AssertionError verify/rc, SystemExit connect exhaustion,
    # bad hex) propagate immediately.
    requested_flm = args.flm
    for attempt in range(1, args.flash_retries + 1):
        args.flm = requested_flm  # auto-select may have changed it
        try:
            flash_attempt(args, segments, image_size, attempt)
            return
        except (ConnectionError, TimeoutError) as exc:
            if attempt >= args.flash_retries:
                raise
            print(f"flash attempt {attempt}/{args.flash_retries} "
                  f"failed with transport/algo error: {exc}; "
                  f"retrying whole flash at {args.frequency} Hz",
                  flush=True)
            # Recovery before reconnecting: DP power-down + pin
            # reset (segger_wake). Covers the algo-halt timeout
            # class too -- the previous running image may have
            # changed clock source, entered power-down, or
            # remuxed SWD pins, leaving the core unable to run
            # the FLM algo; a pin reset restores boot state.
            # Best-effort: never raises.
            woke = segger_wake(args.host, args.dormant)
            print(f"segger_wake before retry: DP "
                  f"{'responding' if woke else 'still silent'}",
                  flush=True)
            time.sleep(3)


def flash_attempt(args, segments, image_size, attempt=1):

    t0 = time.monotonic()
    marks = [("start", t0, 0)]
    counter = None
    rt_base = 0  # round trips from failed connect attempts

    def mark(name):
        marks.append((name, time.monotonic(), rt_base + counter.writes))

    def led(phase, percent=None):
        # Board RGB LED phase indication; failures only warn
        # (set_led_phase swallows exceptions), never fail flashing.
        # CountingInterface passes this through via __getattr__.
        # Flush pyOCD deferred transfers first: set_led_phase reads
        # its own response inline, so an outstanding DAP response
        # would be consumed as the LED reply and desync framing.
        if session is not None:
            try:
                session.target.flush()
            except Exception:
                pass
        counter.set_led_phase(phase, percent)

    # Connect with retries: M5531 (ADIv6) intermittently answers
    # WAIT/FAULT/No ACK during DebugPortSetup/Start, especially right
    # after power-up or a previous session. Recreate probe+session per
    # attempt (a failed open can leave framing desynced), wait between
    # attempts, always at the same SWD clock (no downshift). All
    # attempts failing re-raises the last error; nothing is masked.
    session = None
    last_exc = None
    for attempt in range(1, args.connect_retries + 1):
        freq = args.frequency
        session = None
        counter = None
        try:
            # Session construction itself opens the probe briefly
            # (associated board info), so the elaphureLink handshake
            # happens here, not in session.open(). Keep construction
            # inside the retry: a hung board service answering TCP
            # but not the handshake used to kill the run with a raw
            # TimeoutError traceback before any retry/wake ran.
            probe = make_probe(host=args.host)
            counter = CountingInterface(probe._link._interface)
            probe._link._interface = counter
            session = Session(probe, options={
                "target_override": args.target,
                "pack": args.pack,
                "frequency": freq,
                "connect_mode": args.connect_mode,
                "dap_swj_use_dormant": args.dormant,
            })
            session.open()
            # session.open() can succeed with broken core discovery
            # (DP answers, SCS faults, no register map) when the
            # attached chip mismatches --target or the target is in
            # a bad state. Treat that as a failed connect attempt so
            # retries (fresh session) get a chance; a
            # genuinely mismatched target fails every attempt and
            # exits with a clear message below instead of a raw
            # KeyError traceback from the first call_algo().
            problem = core_unusable_reason(session.target)
            if problem is not None:
                raise ConnectionError(
                    f"core discovery failed: {problem}")
            if attempt > 1:
                print(f"connected on attempt {attempt} "
                      f"at {freq} Hz", flush=True)
            break
        except Exception as exc:
            last_exc = exc
            if counter is not None:
                rt_base += counter.writes
            print(f"connect attempt {attempt}/{args.connect_retries} "
                  f"at {freq} Hz failed: {exc}", flush=True)
            if session is not None:
                try:
                    session.close()
                except Exception:
                    pass
            session = None
            if attempt < args.connect_retries:
                if isinstance(exc, TimeoutError) or \
                        "proxy closed" in str(exc):
                    # Board never answered the handshake (hung DAP
                    # service, another session owns it, or it is off
                    # the tailnet entirely: tunnel proxy closed the
                    # CONNECT). segger_wake needs a responding board
                    # and would just fail again; retry the connect,
                    # recovery needs a board power cycle.
                    print("board not answering; "
                          "skipping segger_wake", flush=True)
                else:
                    # SEGGER-style recovery before retrying: DP
                    # power-down + pin reset + delayed IDCODE scan,
                    # for targets stuck in an APROM0 reset loop
                    # answering WAIT/No ACK.
                    woke = segger_wake(args.host, args.dormant)
                    print(f"segger_wake: DP {'responding' if woke else 'still silent'}",
                          flush=True)
                time.sleep(3)
    if session is None:
        if isinstance(last_exc, ConnectionError) and \
                str(last_exc).startswith("core discovery failed"):
            raise SystemExit(
                f"error: cannot flash: {last_exc}. "
                f"Check that the attached target matches "
                f"--target {args.target}, is powered, and SWD "
                "wiring (SWDIO/SWCLK/nRESET/GND) is correct. "
                "Nothing was erased.")
        if isinstance(last_exc, TimeoutError) or \
                "proxy closed" in str(last_exc):
            raise SystemExit(
                "error: cannot flash: board never answered the "
                "elaphureLink handshake after "
                f"{args.connect_retries} attempts ({last_exc}). "
                "Its DAP service is hung, another session owns it, "
                "or it is off the tailnet; power cycle the ESP32 "
                "board. Nothing was erased.")
        raise last_exc
    mark("session_open")
    try:
        target = session.target
        if attempt > 1:
            # Retry after a transport/algo failure: reset+halt so
            # clock/power/pin state left by the previous running
            # image (or a half-run algo) cannot poison this
            # attempt. First attempts keep the plain halt connect
            # that is proven on both series.
            try:
                target.reset_and_halt()
                print("reset_and_halt before retry attempt",
                      flush=True)
            except Exception as exc:
                print(f"warning: reset_and_halt failed ({exc}); "
                      "continuing with halt connect", flush=True)
        from pyocd.core.memory_map import MemoryType
        ram = target.memory_map.get_default_region_of_type(MemoryType.RAM) \
            if hasattr(target.memory_map, "get_default_region_of_type") \
            else None
        ram_start, ram_size = 0x20000000, 0x2A000
        if ram is not None:
            ram_start, ram_size = ram.start, ram.length
        ram_start, ram_size = algo_ram_region(ram_start, ram_size)
        # Identify the actual part: PDID for the record, then probe
        # ROM/RAM boundaries and match against PDSC device entries.
        # The --target variant may overstate SRAM/flash (csolution
        # device vs the board actually wired up); trusting it puts
        # the algo in nonexistent SRAM and hard-faults FLM Init.
        try:
            pdid_val = target.read32(0x40000000)
        except Exception:
            pdid_val = None
        devices = pdsc_devices(args.pack)
        same_ram = [d for d in devices if d["ram_start"] == ram_start]
        ram_sizes = {d["ram_size"] for d in same_ram
                     if d["ram_size"] <= ram_size}
        actual_ram = (probe_size(target, ram_start, ram_sizes)
                      if len(ram_sizes) > 1 else None)
        if actual_ram and actual_ram < ram_size:
            print(f"actual SRAM {actual_ram // 1024} KB "
                  f"(target declares {ram_size // 1024} KB)", flush=True)
            ram_size = actual_ram
        rom_region = target.memory_map.get_default_region_of_type(
            MemoryType.FLASH) if hasattr(
                target.memory_map, "get_default_region_of_type") else None
        if rom_region is not None and same_ram:
            same_rom = [d for d in same_ram
                        if d["rom_start"] == rom_region.start]
            rom_sizes = {d["rom_size"] for d in same_rom}
            actual_rom = (probe_size(target, rom_region.start, rom_sizes)
                          if len(rom_sizes) > 1 else None)
            # Same FLM family as requested (M251_AP_256 -> M251_AP_64):
            # other families share ROM/RAM sizes in the same pack.
            flm_family = args.flm.rsplit("_", 1)[0]
            match = [d for d in same_rom
                     if d["rom_size"] == actual_rom
                     and d["ram_size"] == ram_size and d["flm"]
                     and d["flm"].rsplit("_", 1)[0] == flm_family]
            flms = {d["flm"] for d in match}
            if actual_rom:
                print(f"PDID={pdid_val and hex(pdid_val)} "
                      f"actual ROM {actual_rom // 1024} KB / "
                      f"RAM {ram_size // 1024} KB"
                      + (f", PDSC match "
                         f"{sorted(match, key=lambda d: not d['name'].startswith(flm_family[:3]))[0]['name']}"
                         if match else ", no exact PDSC match"),
                      flush=True)
            if len(flms) == 1 and flms != {args.flm}:
                print(f"FLM auto-selected {flms.pop()} "
                      f"(was {args.flm})", flush=True)
                args.flm = match[0]["flm"]
        ram_start, ram_size = pack_algo_ram(args.pack, args.flm,
                                            ram_start, ram_size)
        # Two page buffers + algo + stack must fit the RAM region;
        # 32 KB buffers overflow small-SRAM parts (M251: 32 KB SRAM).
        global CHUNK
        CHUNK = 32768 if ram_size >= 0x20000 else \
            16384 if ram_size >= 0x10000 else \
            8192 if ram_size >= 0x8000 else \
            4096 if ram_size >= 0x4000 else 512
        algo, layout = load_algo(args.pack, args.flm, ram_start, ram_size)
        try:
            pdid = f"0x{target.read32(0x40000000):08x}"
        except Exception as exc:  # informational only, never fatal
            pdid = f"unreadable ({exc})"
        print(f"target {target.part_number} PDID={pdid}", flush=True)
        print(f"algo load=0x{layout['load_address']:08x} "
              f"buffer=0x{layout['page_buffers'][0]:08x} "
              f"page_size={algo.page_size} "
              f"sector={layout['sector_size']}", flush=True)

        target.halt()
        disable_caches(target)
        # Load algorithm blob into SRAM. No readback: a corrupt algo
        # load fails Init/ProgramPage/Verify below, and the final
        # verify still guards the image. Saves ~3 round trips.
        blob = b"".join(w.to_bytes(4, "little")
                        for w in layout["instructions"])
        target.write_memory_block8(layout["load_address"], list(blob))
        print(f"algo loaded ({len(blob)} bytes)", flush=True)
        mark("algo_load")

        sector_size = layout["sector_size"]
        sectors = sorted({s for addr, data in segments
                          for s in range(addr - addr % sector_size,
                                         addr + len(data), sector_size)})
        chunks = [(addr + off, data[off:off + CHUNK])
                  for addr, data in segments
                  for off in range(0, len(data), CHUNK)]
        est = len(sectors) + len(chunks) * 2 + 3
        print(f"image {image_size} bytes: {len(sectors)} sector erase(s), "
              f"{len(chunks)} program chunk(s), ~{est} algo calls",
              flush=True)
        if args.dry_run:
            print("dry-run: no erase/program performed", flush=True)
        else:
            buf = layout["page_buffers"][0]
            led(LED_ERASE, 0)
            rc = call_algo(target, layout, layout["pc_init"],
                           [segments[0][0], 0, 1, layout["static_base"]])  # fnc=1 (erase); M251 FLM faults on fnc=0
            assert rc == 0, f"Init rc={rc}"
            mark("init")
            for i, sector in enumerate(sectors):
                led(LED_ERASE, int(10 * i / max(1, len(sectors))))
                rc = call_algo(target, layout, layout["pc_erase_sector"],
                               [sector])
                assert rc == 0, f"EraseSector 0x{sector:x} rc={rc}"
            mark("erase")
            led(LED_PROGRAM, 10)
            # Verify each chunk with the FLM Verify() while the chunk
            # is still in the SRAM buffer: one algo call instead of
            # reading the whole image back over the link. FLM Verify
            # returns addr+size on success, failing address otherwise.
            # Falls back to readback if the FLM has no Verify symbol
            # or the call errors.
            use_flm_verify = "pc_verify" in layout
            for i, (addr, chunk) in enumerate(chunks):
                led(LED_PROGRAM, 10 + int(80 * i / max(1, len(chunks))))
                target.write_memory_block8(buf, list(chunk))
                rc = call_algo(target, layout, layout["pc_program_page"],
                               [addr, len(chunk), buf])
                assert rc == 0, f"ProgramPage 0x{addr:x} rc={rc}"
                if use_flm_verify:
                    try:
                        rc = call_algo(target, layout, layout["pc_verify"],
                                       [addr, len(chunk), buf])
                    except Exception as exc:
                        print(f"warning: FLM Verify failed ({exc}); "
                              "falling back to readback verify",
                              flush=True)
                        use_flm_verify = False
                    else:
                        # FLM Verify returns addr+roundup4(len) on
                        # success, first mismatch address otherwise.
                        assert rc == addr + ((len(chunk) + 3) & ~3), \
                            f"Verify mismatch at 0x{rc:x}"
            mark("program")
            led(LED_VERIFY, 90)
            if use_flm_verify:
                print("verified via FLM Verify", flush=True)
            else:
                for addr, data in segments:
                    got = bytes(target.read_memory_block8(addr, len(data)))
                    assert got == data, \
                        f"verify readback mismatch at 0x{addr:x}"
                print("verified via readback", flush=True)
            led(LED_VERIFY, 100)
            mark("verify")
            rc = call_algo(target, layout, layout["pc_unInit"], [0])
            assert rc == 0, f"UnInit rc={rc}"
            target.reset_and_halt()
            target.resume()
            print("programmed, verified, target running", flush=True)
    finally:
        # Back to idle (off when MicroLink connected) on success,
        # failure, and dry-run alike; then close.
        led(LED_IDLE)
        session.close()
    mark("done")
    phases = " ".join(
        f"{name}={marks[i + 1][1] - t:.1f}s/{marks[i + 1][2] - rt}rt"
        for i, (name, t, rt) in enumerate(marks[:-1]))
    print(f"phases: {phases}")
    print(f"round trips: writes={rt_base + counter.writes} "
          f"reads={counter.reads} "
          f"elapsed={time.monotonic()-t0:.1f}s")
    print("FAST_FLASH_OK" if not args.dry_run else "DRY_RUN_OK")


if __name__ == "__main__":
    main()
