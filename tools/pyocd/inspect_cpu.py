#!/usr/bin/env python3
"""Inspect target CPU state without resetting it (attach mode).

Used after a batch-deploy image produced no UART output, to tell
"running fine but silent" apart from "faulted / locked up / asleep":

  1. Attach over SWD with pack DebugPortStart/Stop disabled, so
     the DebugPortStart nRESET pulse does not reset the target and
     destroy the fault state being inspected. DebugPortSetup still
     runs (dormant activation). DP power-up is done by pyOCD's own
     power_up_debug() instead of the pack sequence (see
     _install_no_reset_powerup).
  2. Read SCS fault/status registers through the MEM-AP while the
     core keeps running (DHCSR, DFSR, CFSR, HFSR, MMFAR, BFAR,
     ICSR VECTACTIVE, VTOR).
  3. Halt briefly, sample PC/LR/SP/xPSR twice, resume. Two PC
     samples distinguish a tight fault/while(1) loop from progress.

Verdict (also the last line, machine-readable):
  CPU_STATE=fault     CFSR/HFSR fault bits set (names listed)
  CPU_STATE=lockup    DHCSR S_LOCKUP (double fault / lockup)
  CPU_STATE=sleep     DHCSR S_SLEEP (WFI/WFE, likely low power)
  CPU_STATE=halted    core halted (BKPT / debug halt, DFSR shown)
  CPU_STATE=running   no fault bits, PC moved between samples
  CPU_STATE=loop      no fault bits, PC identical (while(1) / wait)
  CPU_STATE=inspect-fail  could not attach/read (detail follows)

Exit code 0 when inspection completed (any verdict except
inspect-fail), 1 on inspect-fail. Never erases or writes flash;
the only target writes are DHCSR halt/resume.
"""
import argparse
import json
import sys
import time

from elaphurelink_pyocd import make_probe
from pyocd.core.session import Session
from pyocd.coresight.coresight_target import CoreSightTarget


def _install_no_reset_powerup():
    """Make pyOCD power up the DP itself, without the pack sequence.

    The pack DebugPortStart bundles two things: an nRESET pulse
    (which would destroy the fault state) and DP power-up
    (CSYSPWRUPREQ/CDBGPWRUPREQ). Disabling it via
    disabled_sequences also disables power-up, because pyOCD's
    call_pre_discovery_debug_sequence() returns True whenever the
    sequence merely exists -- even when run_sequence() skipped it
    as disabled -- so DebugPort.power_up_debug() believes the hook
    handled power-up and never asserts the power requests. AP
    accesses then return WAIT ACK.

    Returning False for DebugPortStart makes power_up_debug() fall
    through to its manual CTRL/STAT power request: no nRESET, DP
    powered, sticky errors already cleared by the connect
    sequence. DebugPortStop stays disabled (hook returns True,
    power-down skipped), leaving the DP powered after inspection.
    """
    orig = CoreSightTarget.call_pre_discovery_debug_sequence

    def patched(self, sequence):
        if sequence == "DebugPortStart":
            return False
        return orig(self, sequence)

    CoreSightTarget.call_pre_discovery_debug_sequence = patched

SCS = {
    "DHCSR": 0xE000EDF0,
    "DFSR": 0xE000ED30,
    "CFSR": 0xE000ED28,
    "HFSR": 0xE000ED2C,
    "MMFAR": 0xE000ED34,
    "BFAR": 0xE000ED38,
    "ICSR": 0xE000ED04,
    "VTOR": 0xE000ED08,
    "SHCSR": 0xE000ED24,
}

# CFSR bit names (MMFSR 0-7, BFSR 8-15, UFSR 16-31), Armv8-M.
CFSR_BITS = {
    0: "IACCVIOL", 1: "DACCVIOL", 3: "MUNSTKERR", 4: "MSTKERR",
    5: "MLSPERR", 7: "MMARVALID",
    8: "IBUSERR", 9: "PRECISERR", 10: "IMPRECISERR", 11: "UNSTKERR",
    12: "STKERR", 13: "LSPERR", 15: "BFARVALID",
    16: "UNDEFINSTR", 17: "INVSTATE", 18: "INVPC", 19: "NOCP",
    20: "STKOF", 24: "UNALIGNED", 25: "DIVBYZERO",
}
HFSR_BITS = {1: "VECTTBL", 30: "FORCED", 31: "DEBUGEVT"}
DFSR_BITS = {0: "HALTED", 1: "BKPT", 2: "DWTTRAP", 3: "VCATCH",
             4: "EXTERNAL"}


def bit_names(value, table):
    return [name for bit, name in sorted(table.items())
            if value & (1 << bit)]


def verdict(regs, pc_samples):
    """Pure classification from SCS values + PC samples (testable)."""
    dhcsr = regs.get("DHCSR", 0)
    cfsr = regs.get("CFSR", 0)
    hfsr = regs.get("HFSR", 0)
    # MMARVALID/BFARVALID alone are address-valid flags, not faults.
    fault_mask = cfsr & ~((1 << 7) | (1 << 15))
    if dhcsr & (1 << 19):  # S_LOCKUP
        return "lockup"
    if fault_mask or (hfsr & ((1 << 1) | (1 << 30))):
        return "fault"
    if dhcsr & (1 << 17):  # S_HALT
        return "halted"
    if dhcsr & (1 << 18):  # S_SLEEP
        return "sleep"
    if len(pc_samples) >= 2 and pc_samples[0] == pc_samples[1]:
        return "loop"
    return "running"


def inspect(args):
    _install_no_reset_powerup()
    probe = make_probe(host=args.host)
    session = Session(probe, options={
        "target_override": args.target,
        "pack": args.pack,
        "frequency": args.frequency,
        # Attach: do not halt/reset on connect. Keep default
        # DebugPortSetup (dormant activation, no reset) but disable
        # pack DebugPortStart/Stop: Start pulses nRESET, which
        # would clear the fault state this tool exists to observe.
        "connect_mode": "attach",
        "pack.debug_sequences.disabled_sequences":
            ["DebugPortStart", "DebugPortStop"],
        "dap_swj_use_dormant": args.dormant,
        "resume_on_disconnect": True,
    })
    session.open()
    try:
        target = session.target
        regs = {}
        for name, addr in SCS.items():
            try:
                regs[name] = target.read32(addr)
            except Exception as exc:
                regs[name] = None
                print(f"read {name} failed: {exc}", flush=True)
        if regs.get("DHCSR") is None:
            raise ConnectionError("DHCSR unreadable (AP/core fault?)")

        pc_samples = []
        core_regs = {}
        was_halted = bool(regs["DHCSR"] & (1 << 17))
        try:
            for i in range(2):
                target.halt()
                pc = target.read_core_register("pc")
                pc_samples.append(pc)
                if i == 0:
                    for r in ("lr", "sp", "xpsr"):
                        try:
                            core_regs[r] = target.read_core_register(r)
                        except Exception:
                            core_regs[r] = None
                if not was_halted:
                    target.resume()
                if i == 0:
                    time.sleep(args.sample_interval)
        except Exception as exc:
            print(f"core register sampling failed: {exc}", flush=True)
            try:
                if not was_halted:
                    target.resume()
            except Exception:
                pass

        state = verdict({k: (v or 0) for k, v in regs.items()},
                        pc_samples)
        vectactive = (regs.get("ICSR") or 0) & 0x1FF
        result = {
            "state": state,
            "regs": {k: (None if v is None else f"0x{v:08x}")
                     for k, v in regs.items()},
            "cfsr_bits": bit_names(regs.get("CFSR") or 0, CFSR_BITS),
            "hfsr_bits": bit_names(regs.get("HFSR") or 0, HFSR_BITS),
            "dfsr_bits": bit_names(regs.get("DFSR") or 0, DFSR_BITS),
            "vectactive": vectactive,
            "pc_samples": [f"0x{pc:08x}" for pc in pc_samples],
            "core_regs": {k: (None if v is None else f"0x{v:08x}")
                          for k, v in core_regs.items()},
        }
        print(json.dumps(result, indent=2))
        print(f"CPU_STATE={state} vectactive={vectactive} "
              f"cfsr={result['cfsr_bits']} hfsr={result['hfsr_bits']} "
              f"pc={result['pc_samples']}", flush=True)
        return 0
    finally:
        try:
            session.close()
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="100.67.155.22")
    ap.add_argument("--target", default="m252kg6ae")
    ap.add_argument("--dormant", action="store_true",
                    help="ADIv6 targets only (e.g. M5531); leave off "
                         "for ADIv5 M251/M252 (Cortex-M23)")
    ap.add_argument("--pack", required=True)
    ap.add_argument("--frequency", type=int, default=2000000)
    ap.add_argument("--retries", type=int, default=3,
                    help="attach attempts (board link is intermittent)")
    ap.add_argument("--sample-interval", type=float, default=0.3,
                    help="seconds between the two PC samples")
    args = ap.parse_args()
    last_exc = None
    for attempt in range(1, args.retries + 1):
        try:
            return inspect(args)
        except Exception as exc:
            last_exc = exc
            print(f"inspect attempt {attempt}/{args.retries} "
                  f"failed: {exc}", flush=True)
            if attempt < args.retries:
                time.sleep(3)
    print(f"CPU_STATE=inspect-fail detail={last_exc}", flush=True)
    return 1


if __name__ == "__main__":
    sys.exit(main())
