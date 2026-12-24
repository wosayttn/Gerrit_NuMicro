#!/usr/bin/env python3
"""Fast flash for NuMicro targets via Wi-Fi DAPLink over high-latency links.

Why: the M2L31/M251 FLM page size is small, so pyOCD's FileProgrammer
makes hundreds of DAP round trips for a small image. Over a Tailscale
DERP relay (~235 ms RTT) that is >100 s. The FLM ProgramPage
implementation loops over an arbitrary size in 4-byte words, so this
script:

  * performs a clean SYSRESETREQ + VC_CORERESET halt (instruction 0 of
    Reset_Handler) BEFORE probing memory or loading the FLM, wiping
    dirty MPU/XN, SAU, Cache, Clock, WDT, and NVIC state from any
    previous firmware,
  * masks interrupts (PRIMASK=1) and forces Privileged+MSP (CONTROL=0)
    on every FLM call,
  * loads the official FLM algorithm into SRAM once,
  * writes the whole image into a large SRAM buffer with block writes,
  * calls Init / EraseSector / ProgramPage / Verify / UnInit,
  * supports both standalone CLI invocation and persistent single-session
    batch flashing via FlashSession (used by batch_deploy.py).

Usage:
  fast_flash.py <file.hex> --pack NuMicroM23.pack [--target m252kg6ae]
                [--host dap-fda20c.local] [--adi-version 5] [--dry-run]

Intel HEX only: segment addresses come from the file.
"""
import argparse
import io
import re
import struct
import time
import zipfile
import xml.etree.ElementTree as ET

from elaphurelink_pyocd import (
    LED_ERASE,
    LED_IDLE,
    LED_PROGRAM,
    LED_VERIFY,
    ElaphureLinkInterface,
    install_clean_debug_sequences,
    install_probe_before_dormant_swj,
    make_probe,
    raw_swd_reset_and_halt,
)
from pyocd.core.memory_map import MemoryType, RamRegion
from pyocd.core.session import Session
from pyocd.core.target import Target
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
    (e.g. M2L31/M251, RAM at 0x20000000) keep their full default region.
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
    """Parse PDSC device entries: name, ROM/RAM sizes, FLM + algo window."""
    def collect(elem, mem, algo):
        mem, algo = dict(mem), dict(algo)
        for child in elem:
            if child.tag == "memory" and (child.get("name")
                                           or child.get("id")):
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
    algo/buffers outside that window hard-faults FLM Init.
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


def load_algo(pack_path, flm_name, ram_start, ram_size, chunk_size=None):
    if chunk_size is None:
        chunk_size = CHUNK
    with zipfile.ZipFile(pack_path) as z:
        names = [n for n in z.namelist() if n.endswith(flm_name)]
        if not names:
            raise SystemExit(f"{flm_name} not found in {pack_path}")
        algo = PackFlashAlgo(io.BytesIO(z.read(names[0])))
    layout = algo.get_pyocd_flash_algo(
        chunk_size, RamRegion(start=ram_start, length=ram_size))
    if "Verify" in algo.symbols:
        layout["pc_verify"] = (layout["load_address"] + 4
                               + algo.symbols["Verify"]) | 1
    layout["sector_size"] = algo.sector_sizes[0][1] \
        if algo.sector_sizes else 4096
    return algo, layout


def call_algo(target, layout, entry_pc, args, deadline=None):
    """Call an FLM function; return r0. LR points at the BKPT header.

    Masks interrupts (PRIMASK=1) and forces Privileged + MSP (CONTROL=0)
    so pending IRQs/SysTick or unprivileged/PSP state left by a previous
    image cannot hijack FLM execution and jump into erased flash.
    """
    regs = ["r0", "r1", "r2", "r3"][:len(args)] + ["sp", "lr", "pc", "xpsr"]
    vals = list(args) + [
        layout["begin_stack"],
        layout["load_address"] | 1,   # BKPT header, Thumb
        entry_pc,
        0x01000000,                   # xPSR Thumb bit
    ]
    core = getattr(target, "selected_core", None)
    by_name = core.core_registers.by_name if core is not None else {}
    if "primask" in by_name:
        regs.append("primask")
        vals.append(1)
    if "faultmask" in by_name:
        regs.append("faultmask")
        vals.append(0)
    if "basepri" in by_name:
        regs.append("basepri")
        vals.append(0)
    if "control" in by_name:
        regs.append("control")
        vals.append(0)

    target.write_core_registers_raw(regs, vals)
    target.resume()
    call_deadline = time.monotonic() + 20
    if deadline is not None:
        call_deadline = min(call_deadline, deadline)
    while time.monotonic() < call_deadline:
        if str(target.get_state()).endswith("HALTED"):
            return target.read_core_register("r0")
        time.sleep(0.05)
    raise TimeoutError(f"algo call pc=0x{entry_pc:08x} did not halt")


def core_unusable_reason(target):
    """Return why core discovery failed, or None if the core is usable."""
    problem = None
    core = getattr(target, "selected_core", None)
    if core is None:
        problem = "no core discovered"
    else:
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


def clean_reset_and_halt(target):
    """Reset the MCU via SYSRESETREQ + VC_CORERESET and halt at instruction 0.

    SYSRESETREQ preserves debug logic (DHCSR.C_DEBUGEN + DEMCR.VC_CORERESET)
    on both M251/M252 (where external pin nRESET wipes DEMCR) and M5531, so
    the core halts at Reset_Handler before executing a single instruction of
    the previous firmware. This cleanly resets MPU (S/NS), SAU, Caches,
    clocks, WDT, NVIC, SysTick, and SRAM power-gating in one shot.
    """
    try:
        target.reset_and_halt(reset_type=Target.ResetType.SYSRESETREQ)
        return True
    except Exception as exc:
        print(f"warning: SYSRESETREQ reset_and_halt failed ({exc}); "
              "falling back to manual VC_CORERESET + halt", flush=True)
    # Manual fallback
    DHCSR = 0xE000EDF0
    DEMCR = 0xE000EDFC
    AIRCR = 0xE000ED0C
    S_HALT = 1 << 17
    try:
        target.write32(DHCSR, 0xA05F0003)
        target.write32(DEMCR, 0x01000001)
        try:
            target.write32(AIRCR, 0x05FA0004)
        except Exception:
            pass
        for _ in range(60):
            time.sleep(0.01)
            if target.read32(DHCSR) & S_HALT:
                target.write32(DEMCR, 0)
                return True
    except Exception as exc:
        print(f"warning: manual VC_CORERESET fallback failed ({exc})",
              flush=True)
    target.halt()
    return False


def disable_caches(target):
    """Turn off D-cache/I-cache for the program/verify session."""
    SCB_CTR = 0xE000ED7C
    SCB_CCR = 0xE000ED14
    SCB_ICIALLU = 0xE000EF50
    try:
        ctr = target.read32(SCB_CTR)
        ccr = target.read32(SCB_CCR)
    except Exception as exc:
        print(f"warning: cache disable skipped ({exc})", flush=True)
        return
    mask = 0
    if ctr & 0xF:            # DminLine != 0: D-cache present
        mask |= 1 << 16      # CCR.DC
    if (ctr >> 16) & 0xF:    # IminLine != 0: I-cache present
        mask |= 1 << 17      # CCR.IC
    if mask and (ccr & mask):
        target.write32(SCB_CCR, ccr & ~mask)
        if (ctr >> 16) & 0xF:
            try:
                target.write32(SCB_ICIALLU, 0)
            except Exception:
                pass
        print(f"caches disabled for flashing "
              f"(CCR 0x{ccr:08x} -> 0x{ccr & ~mask:08x})", flush=True)


def disable_mpu(target):
    """Turn off MPU (Secure + Non-Secure), SAU, and SysTick left by old image."""
    MPU_TYPE = 0xE000ED90
    MPU_CTRL = 0xE000ED94
    MPU_CTRL_NS = 0xE002ED94
    SAU_CTRL = 0xE000EDD0
    SYST_CSR = 0xE000E010
    try:
        if (target.read32(MPU_TYPE) >> 8) & 0xFF:
            ctrl = target.read32(MPU_CTRL)
            if ctrl & 1:
                target.write32(MPU_CTRL, 0)
                print(f"MPU disabled for flashing "
                      f"(MPU_CTRL 0x{ctrl:08x} -> 0)", flush=True)
    except Exception as exc:
        print(f"warning: MPU disable skipped ({exc})", flush=True)
    # Best-effort Non-Secure MPU and SAU cleanup (Armv8-M TrustZone cores)
    for name, addr in (("MPU_CTRL_NS", MPU_CTRL_NS), ("SAU_CTRL", SAU_CTRL)):
        try:
            val = target.read32(addr)
            if val & 1:
                target.write32(addr, 0)
                print(f"{name} disabled for flashing (0x{val:08x} -> 0)",
                      flush=True)
        except Exception:
            pass
    # Stop SysTick so it cannot tick/pend during FLM execution
    try:
        syst = target.read32(SYST_CSR)
        if syst & 0x3:
            target.write32(SYST_CSR, 0)
    except Exception:
        pass


def _configure_probe_transfer(session):
    """Set generous DAP_Transfer WAIT retry count for Wi-Fi / flash ops."""
    try:
        proto = session.probe._link._protocol
        proto.transfer_configure(idle_cycles=0, wait_retry=500,
                                 match_retry=100)
    except Exception:
        pass


def segger_wake(host, dormant, adi_version=0):
    """Recover a target stuck in reset loop, sleep, or WAIT-ACK deadlock.

    First attempts raw_swd_reset_and_halt(force_pin_reset=True) which uses
    ESP32-side atomic EL_RESET_HALT when supported (or PC-side pin reset +
    SYSRESETREQ catch). Guarantees DP.ABORT=0x1F and DP powered up on return.
    Best-effort only: never raises, returns True if target responded.
    """
    eff_adi = adi_version if adi_version in (5, 6) else (6 if dormant else 5)
    try:
        res = raw_swd_reset_and_halt(host, adi_version=eff_adi,
                                     force_pin_reset=True)
        if res.get("halted") or res.get("dpidr"):
            via = "fw-atomic" if res.get("via_fw") else "pc-fallback"
            print(f"reset_and_halt ({via}): dpidr=0x{res['dpidr']:08x} "
                  f"dhcsr=0x{res['dhcsr']:08x} halted={res['halted']}",
                  flush=True)
            return True
    except Exception as exc:
        print(f"warning: reset_and_halt recovery failed ({exc})", flush=True)
    return False


class FlashSession:
    """Persistent pyOCD flashing + CPU inspection session for batch_deploy.

    Eliminates per-image TCP/SWD reconnect churn, per-image CMSIS-PACK
    parsing, and the free-run race window between images. Automatically
    recovers via pin-reset + atomic reset_and_halt on transport/SWD errors.
    """

    def __init__(self, host, target, pack, flm, frequency=2000000,
                 connect_mode="halt", dormant=False, adi_version=0,
                 connect_retries=5, flash_retries=3):
        self.host = host
        self.target_name = target
        self.pack = pack
        self.requested_flm = flm
        self.flm = flm
        self.frequency = frequency
        self.connect_mode = connect_mode
        self.dormant = dormant
        self.adi_version = adi_version if adi_version in (5, 6) else (
            6 if dormant else 0)
        self.connect_retries = connect_retries
        self.flash_retries = flash_retries

        self.session = None
        self.counter = None
        self.algo = None
        self.layout = None
        self.chunk_size = CHUNK
        self.actual_rom = None
        self.rom_start = 0
        self.ram_start = 0x20000000
        self.ram_size = 0x2A000
        self.pdid = None

    def _led(self, phase, percent=None):
        if self.counter is None:
            return
        if self.session is not None:
            try:
                self.session.target.flush()
            except Exception:
                pass
        self.counter.set_led_phase(phase, percent)

    def close(self, abort=False):
        if self.session is not None:
            if abort:
                # Socket is already timed out / broken: drop it immediately
                # without sending LED or DAP teardown packets that would block.
                try:
                    if self.counter is not None:
                        self.counter.force_close()
                except Exception:
                    pass
            else:
                try:
                    self._led(LED_IDLE)
                except Exception:
                    pass
                try:
                    self.session.close()
                except Exception:
                    pass
            self.session = None
            self.counter = None

    def open(self, force_pin_reset=False):
        """Open (or reopen) the pyOCD session and prepare FLM metadata."""
        self.close()
        install_probe_before_dormant_swj()
        install_clean_debug_sequences()

        if force_pin_reset:
            segger_wake(self.host, self.dormant, self.adi_version)

        last_exc = None
        for attempt in range(1, self.connect_retries + 1):
            session = None
            counter = None
            try:
                probe = make_probe(host=self.host)
                counter = CountingInterface(probe._link._interface)
                probe._link._interface = counter
                use_dormant = False if self.adi_version == 5 else (
                    True if self.adi_version == 6 else self.dormant)
                session = Session(probe, options={
                    "target_override": self.target_name,
                    "pack": self.pack,
                    "frequency": self.frequency,
                    "connect_mode": self.connect_mode,
                    "dap_swj_use_dormant": use_dormant,
                    # Override M5531 pack's 72.8ms free-run DebugPortStart
                    # and DP-power-down DebugPortStop.
                    "pack.debug_sequences.disabled_sequences": [
                        "DebugPortStart", "DebugPortStop"
                    ],
                })
                session.open()
                _configure_probe_transfer(session)
                problem = core_unusable_reason(session.target)
                if problem is not None:
                    raise ConnectionError(f"core discovery failed: {problem}")
                self.session = session
                self.counter = counter
                if attempt > 1:
                    print(f"connected on attempt {attempt} "
                          f"at {self.frequency} Hz", flush=True)
                break
            except Exception as exc:
                last_exc = exc
                print(f"connect attempt {attempt}/{self.connect_retries} "
                      f"at {self.frequency} Hz failed: {exc}", flush=True)
                if session is not None:
                    try:
                        session.close()
                    except Exception:
                        pass
                if attempt < self.connect_retries:
                    if isinstance(exc, TimeoutError) or \
                            "proxy closed" in str(exc):
                        print("board not answering; skipping recovery",
                              flush=True)
                    else:
                        woke = segger_wake(self.host, self.dormant,
                                           self.adi_version)
                        print(f"recovery: DP "
                              f"{'responding' if woke else 'still silent'}",
                              flush=True)
                    time.sleep(2)
        if self.session is None:
            if isinstance(last_exc, ConnectionError) and \
                    str(last_exc).startswith("core discovery failed"):
                raise SystemExit(
                    f"error: cannot flash: {last_exc}. "
                    f"Check that the attached target matches "
                    f"--target {self.target_name}, is powered, and SWD "
                    "wiring (SWDIO/SWCLK/nRESET/GND) is correct. "
                    "Nothing was erased.")
            if isinstance(last_exc, TimeoutError) or \
                    "proxy closed" in str(last_exc):
                raise SystemExit(
                    "error: cannot flash: board never answered the "
                    "elaphureLink handshake after "
                    f"{self.connect_retries} attempts ({last_exc}). "
                    "Nothing was erased.")
            raise last_exc

        # Always reset_and_halt BEFORE probing ROM/RAM sizes or loading FLM!
        target = self.session.target
        clean_reset_and_halt(target)
        disable_caches(target)
        disable_mpu(target)

        if self.layout is None:
            self._discover_geometry_and_algo(target)

    def _discover_geometry_and_algo(self, target):
        ram = target.memory_map.get_default_region_of_type(MemoryType.RAM) \
            if hasattr(target.memory_map, "get_default_region_of_type") \
            else None
        ram_start, ram_size = 0x20000000, 0x2A000
        if ram is not None:
            ram_start, ram_size = ram.start, ram.length
        ram_start, ram_size = algo_ram_region(ram_start, ram_size)
        try:
            pdid_val = target.read32(0x40000000)
        except Exception:
            pdid_val = None
        self.pdid = pdid_val

        devices = pdsc_devices(self.pack)
        same_ram = [d for d in devices if d["ram_start"] == ram_start]
        ram_sizes = {d["ram_size"] for d in same_ram
                     if d["ram_size"] <= ram_size}
        actual_ram = (probe_size(target, ram_start, ram_sizes)
                      if len(ram_sizes) > 1 else None)
        if actual_ram and actual_ram < ram_size:
            print(f"actual SRAM {actual_ram // 1024} KB "
                  f"(target declares {ram_size // 1024} KB)", flush=True)
            ram_size = actual_ram

        flm_name = self.requested_flm
        rom_region = target.memory_map.get_default_region_of_type(
            MemoryType.FLASH) if hasattr(
                target.memory_map, "get_default_region_of_type") else None
        actual_rom = None
        if rom_region is not None and same_ram:
            self.rom_start = rom_region.start
            same_rom = [d for d in same_ram
                        if d["rom_start"] == rom_region.start]
            rom_sizes = {d["rom_size"] for d in same_rom}
            actual_rom = (probe_size(target, rom_region.start, rom_sizes)
                          if len(rom_sizes) > 1 else None)
            flm_family = flm_name.rsplit("_", 1)[0]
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
            if len(flms) == 1 and flms != {flm_name}:
                print(f"FLM auto-selected {flms.pop()} (was {flm_name})",
                      flush=True)
                flm_name = match[0]["flm"]
        self.actual_rom = actual_rom
        self.flm = flm_name

        ram_start, ram_size = pack_algo_ram(self.pack, flm_name,
                                            ram_start, ram_size)
        self.ram_start, self.ram_size = ram_start, ram_size
        self.chunk_size = (
            32768 if ram_size >= 0x20000 else
            16384 if ram_size >= 0x10000 else
            8192 if ram_size >= 0x8000 else
            4096 if ram_size >= 0x4000 else 512
        )
        self.algo, self.layout = load_algo(
            self.pack, flm_name, ram_start, ram_size,
            chunk_size=self.chunk_size)
        print(f"target {target.part_number} "
              f"PDID={pdid_val and hex(pdid_val)}", flush=True)
        print(f"algo load=0x{self.layout['load_address']:08x} "
              f"buffer=0x{self.layout['page_buffers'][0]:08x} "
              f"page_size={self.algo.page_size} "
              f"sector={self.layout['sector_size']} "
              f"chunk={self.chunk_size}", flush=True)

    def _program_once(self, segments, image_size, dry_run=False, timeout=180):
        t0 = time.monotonic()
        deadline = t0 + max(30, timeout)
        target = self.session.target
        layout = self.layout
        counter = self.counter
        writes_start = counter.writes
        marks = [("start", t0, 0)]

        def mark(name):
            marks.append((name, time.monotonic(),
                          counter.writes - writes_start))

        def check_deadline(stage):
            if time.monotonic() > deadline:
                raise TimeoutError(
                    f"image flash timed out during {stage} after {timeout}s")

        # Check oversize against actual probed ROM before erasing anything.
        if self.actual_rom:
            rom_end = self.rom_start + self.actual_rom
            over = [(a, a + len(d)) for a, d in segments
                    if a < rom_end < a + len(d) or a >= rom_end]
            if over:
                raise SystemExit(
                    f"image oversize: segment(s) {over} exceed "
                    f"actual ROM end 0x{rom_end:x} "
                    f"({self.actual_rom // 1024} KB); not erased")

        # Clean SYSRESETREQ + VC_CORERESET halt before every image!
        clean_reset_and_halt(target)
        disable_caches(target)
        disable_mpu(target)
        mark("reset_halt")

        blob = b"".join(w.to_bytes(4, "little")
                        for w in layout["instructions"])
        target.write_memory_block8(layout["load_address"], list(blob))
        mark("algo_load")

        sector_size = layout["sector_size"]
        sectors = sorted({s for addr, data in segments
                          for s in range(addr - addr % sector_size,
                                         addr + len(data), sector_size)})
        chunks = [(addr + off, data[off:off + self.chunk_size])
                  for addr, data in segments
                  for off in range(0, len(data), self.chunk_size)]
        est = len(sectors) + len(chunks) * 2 + 3
        print(f"image {image_size} bytes: {len(sectors)} sector erase(s), "
              f"{len(chunks)} program chunk(s), ~{est} algo calls",
              flush=True)
        resumed_at = None
        if dry_run:
            print("dry-run: no erase/program performed", flush=True)
        else:
            buf = layout["page_buffers"][0]
            self._led(LED_ERASE, 0)
            rc = call_algo(target, layout, layout["pc_init"],
                           [segments[0][0], 0, 1, layout["static_base"]],
                           deadline=deadline)
            assert rc == 0, f"Init rc={rc}"
            mark("init")
            last_pct = 0
            for i, sector in enumerate(sectors):
                check_deadline(f"erase {i}/{len(sectors)}")
                pct = int(10 * i / max(1, len(sectors)))
                if pct != last_pct:
                    self._led(LED_ERASE, pct)
                    last_pct = pct
                if i > 0 and (i % 40) == 0:
                    print(f"erasing sector {i}/{len(sectors)}...", flush=True)
                rc = call_algo(target, layout, layout["pc_erase_sector"],
                               [sector], deadline=deadline)
                assert rc == 0, f"EraseSector 0x{sector:x} rc={rc}"
            mark("erase")
            self._led(LED_PROGRAM, 10)
            last_pct = 10
            use_flm_verify = "pc_verify" in layout
            for i, (addr, chunk) in enumerate(chunks):
                check_deadline(f"program chunk {i+1}/{len(chunks)}")
                pct = 10 + int(80 * i / max(1, len(chunks)))
                if pct != last_pct:
                    self._led(LED_PROGRAM, pct)
                    last_pct = pct
                print(f"chunk {i+1}/{len(chunks)} addr=0x{addr:x} "
                      f"len={len(chunk)}", flush=True)
                target.write_memory_block8(buf, list(chunk))
                try:
                    rc = call_algo(target, layout,
                                   layout["pc_program_page"],
                                   [addr, len(chunk), buf],
                                   deadline=deadline)
                except TimeoutError:
                    check_deadline(f"program retry {i+1}/{len(chunks)}")
                    print(f"ProgramPage timeout at 0x{addr:x}; "
                          "halt and retry once", flush=True)
                    target.halt()
                    target.write_memory_block8(buf, list(chunk))
                    rc = call_algo(target, layout,
                                   layout["pc_program_page"],
                                   [addr, len(chunk), buf],
                                   deadline=deadline)
                assert rc == 0, f"ProgramPage 0x{addr:x} rc={rc}"
                if use_flm_verify:
                    try:
                        rc = call_algo(target, layout, layout["pc_verify"],
                                       [addr, len(chunk), buf],
                                       deadline=deadline)
                    except Exception as exc:
                        print(f"warning: FLM Verify failed ({exc}); "
                              "falling back to readback verify",
                              flush=True)
                        use_flm_verify = False
                    else:
                        assert rc == addr + ((len(chunk) + 3) & ~3), \
                            f"Verify mismatch at 0x{rc:x}"
            mark("program")
            self._led(LED_VERIFY, 90)
            if use_flm_verify:
                print("verified via FLM Verify", flush=True)
            else:
                for addr, data in segments:
                    check_deadline("readback verify")
                    got = bytes(target.read_memory_block8(addr, len(data)))
                    assert got == data, \
                        f"verify readback mismatch at 0x{addr:x}"
                print("verified via readback", flush=True)
            self._led(LED_VERIFY, 100)
            mark("verify")
            rc = call_algo(target, layout, layout["pc_unInit"], [0],
                           deadline=deadline)
            assert rc == 0, f"UnInit rc={rc}"
            # Clean SYSRESETREQ + halt, then resume so new firmware boots fresh.
            clean_reset_and_halt(target)
            target.resume()
            resumed_at = time.monotonic()
            self._led(LED_IDLE)
            print("programmed, verified, target running", flush=True)
        mark("done")
        phases = " ".join(
            f"{name}={marks[i + 1][1] - t:.1f}s/{marks[i + 1][2] - rt}rt"
            for i, (name, t, rt) in enumerate(marks[:-1]))
        print(f"phases: {phases}", flush=True)
        print(f"elapsed={time.monotonic() - t0:.1f}s", flush=True)
        return resumed_at

    def flash_image(self, segments, image_size, dry_run=False, timeout=180):
        """Flash one image with automatic pin-reset + reconnect recovery.

        Returns (ok, detail_msg, resumed_at).
        """
        last_err = ""
        for attempt in range(1, self.flash_retries + 1):
            try:
                if self.session is None:
                    self.open(force_pin_reset=(attempt > 1))
                resumed_at = self._program_once(segments, image_size,
                                                dry_run=dry_run,
                                                timeout=timeout)
                return True, "FAST_FLASH_OK", resumed_at
            except SystemExit as exc:
                # Deterministic error (oversize / target mismatch)
                return False, str(exc), None
            except AssertionError as exc:
                # Deterministic verify/FLM rc mismatch: retry once with
                # clean pin-reset in case dirty clock/flash state caused it.
                last_err = str(exc)
                if attempt >= min(2, self.flash_retries):
                    return False, last_err, None
                print(f"flash attempt {attempt} assertion failed ({exc}); "
                      "reopening with pin-reset", flush=True)
                self.close(abort=True)
                segger_wake(self.host, self.dormant, self.adi_version)
                time.sleep(1)
            except Exception as exc:
                last_err = f"{type(exc).__name__}: {exc}"
                if attempt >= self.flash_retries:
                    self.close(abort=True)
                    return False, last_err, None
                print(f"flash attempt {attempt}/{self.flash_retries} "
                      f"failed ({last_err}); recovering with reset_and_halt",
                      flush=True)
                self.close(abort=True)
                segger_wake(self.host, self.dormant, self.adi_version)
                time.sleep(1)
        return False, last_err, None

    def inspect_cpu(self, sample_interval=0.3):
        """Inspect CPU state on the already-open session without resetting.

        Fails fast if DHCSR is unreadable or transport times out (avoids
        stacking 9 sequential timeouts when a firmware puts SWD to sleep).
        """
        from inspect_cpu import (CFSR_BITS, DFSR_BITS, HFSR_BITS, SCS,
                                 bit_names, verdict)
        if self.session is None:
            return "inspect-fail", "session not open"
        target = self.session.target
        try:
            # Read DHCSR first; if SWD is asleep or broken, fail immediately.
            dhcsr = target.read32(SCS["DHCSR"])
            regs = {"DHCSR": dhcsr}
            for name, addr in SCS.items():
                if name == "DHCSR":
                    continue
                try:
                    regs[name] = target.read32(addr)
                except (TimeoutError, ConnectionError, OSError):
                    raise
                except Exception:
                    regs[name] = None
            pc_samples = []
            was_halted = bool(dhcsr & (1 << 17))
            try:
                for i in range(2):
                    target.halt()
                    pc_samples.append(target.read_core_register("pc"))
                    if not was_halted:
                        target.resume()
                    if i == 0:
                        time.sleep(sample_interval)
            except (TimeoutError, ConnectionError, OSError):
                raise
            except Exception:
                try:
                    if not was_halted:
                        target.resume()
                except Exception:
                    pass
            state = verdict({k: (v or 0) for k, v in regs.items()},
                            pc_samples)
            vectactive = (regs.get("ICSR") or 0) & 0x1FF
            cfsr_b = bit_names(regs.get("CFSR") or 0, CFSR_BITS)
            hfsr_b = bit_names(regs.get("HFSR") or 0, HFSR_BITS)
            pcs = [f"0x{pc:08x}" for pc in pc_samples]
            detail = (f"CPU_STATE={state} vectactive={vectactive} "
                      f"cfsr={cfsr_b} hfsr={hfsr_b} pc={pcs}")
            return state, detail
        except Exception as exc:
            # Target may have entered deep sleep / lost SWD; force clean
            # reconnect on next flash_image without blocking on dead socket.
            self.close(abort=True)
            return "inspect-fail", f"CPU_STATE=inspect-fail detail={exc}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--pack", required=True)
    ap.add_argument("--flm", default="M2L31_AP_512.FLM")
    ap.add_argument("--target", default="m2l31kidae")
    ap.add_argument("--host", default=None)
    ap.add_argument("--frequency", type=int, default=2000000,
                    help="SWD clock in Hz (default 2000000)")
    ap.add_argument("--connect-mode", default="halt",
                    choices=["halt", "pre-reset", "under-reset", "attach"])
    ap.add_argument("--dormant", action="store_true",
                    help="ADIv6 targets (e.g. M5531): allow dormant wake")
    ap.add_argument("--adi-version", type=int, default=0, choices=[0, 5, 6],
                    help="5=ADIv5 (never dormant), 6=ADIv6 (probe-before-dormant), 0=auto")
    ap.add_argument("--connect-retries", type=int, default=5)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--flash-retries", type=int, default=3)
    args = ap.parse_args()

    segments = load_image(args.file)
    image_size = sum(len(data) for _, data in segments)
    print("image segments: " + ", ".join(
        f"0x{addr:x}+{len(data)}" for addr, data in segments),
        flush=True)

    fs = FlashSession(
        host=args.host,
        target=args.target,
        pack=args.pack,
        flm=args.flm,
        frequency=args.frequency,
        connect_mode=args.connect_mode,
        dormant=args.dormant,
        adi_version=args.adi_version,
        connect_retries=args.connect_retries,
        flash_retries=args.flash_retries,
    )
    try:
        ok, msg, _ = fs.flash_image(segments, image_size, dry_run=args.dry_run)
        if not ok:
            raise SystemExit(f"error: {msg}")
        print("FAST_FLASH_OK" if not args.dry_run else "DRY_RUN_OK")
    finally:
        fs.close()


if __name__ == "__main__":
    main()
