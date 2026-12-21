#!/usr/bin/env python3
"""Batch-flash every build artifact to the M251 board and capture UART.

For each .hex produced by the VSCode build workflow (the
``firmware-artifacts`` artifact, which preserves the SampleCode tree):

  1. print ``=== <path> ===``
  2. flash it with fast_flash.py (Intel HEX segment addresses,
     APROM images at 0x00000000; Cortex-M23 DP is ADIv5, so no
     dormant activation) through the Wi-Fi DAPLink board
  3. capture the target UART (TCP2UART, port 1234) for up to
     --run-seconds (default 5) after flashing; the target is reset
     and resumed by fast_flash, so this is its boot/run output
  4. print the UART output, classify the result, move to the next

One failure never stops the batch, but --max-consecutive-flash-fail
(default 5) aborts it: that many flash failures in a row almost
certainly means the target locked up, and grinding through the rest
would only produce flash-fail rows (run #10 burned ~15 min on seven
consecutive "No cores were discovered" failures, then hit the
350-minute job timeout at image 271/452). Results are written as
JSON and a Markdown summary (also appended to $GITHUB_STEP_SUMMARY
by the workflow) after every image, so a job timeout or abort still
leaves a partial summary instead of losing the whole run (run #10
produced no summary at all). Classification per image:

  ok          flashed, UART produced output
  no-uart     flashed, no UART output within the run window
  flash-fail  fast_flash failed (connect/erase/program/verify)
  skipped     image larger than APROM (256 KB, M252KG6AE) or empty
  skipped-special
              LDROM/ISP/XOM image, or any image whose HEX segments
              do not start at APROM base 0x00000000 / extend past
              APROM (LDROM is linked at 0x00100000, MultiBoot
              Boot1-3 at APROM offsets): not a standalone APROM
              program, not flashed by default because booting one
              from APROM can lock up the target and break the rest
              of the batch. Pass --include-special to flash anyway
              (fast_flash still programs the HEX addresses as-is,
              so an LDROM image goes to LDROM, not APROM).

Usage (CI and local VM alike; set DAPLINK_TUNNEL_PROXY=1 on the VM):
  batch_deploy_m251.py --artifacts-dir artifacts --pack NuMicroM23_DFP.pack \
      [--context llvm|gcc|armclang|all] [--project-filter TEXT] \
      [--shard-index 0 --shard-count 4] [--limit N] [--run-seconds 5]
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

APROM_BASE = 0x00000000
APROM_SIZE = 256 * 1024  # M252KG6AE, the csolution device
CONTEXT_DIRS = {"llvm": ["LLVM"], "gcc": ["GNUC"],
                "armclang": ["ARMCLANG"],
                "all": ["LLVM", "GNUC", "ARMCLANG"]}
# Images that are not standalone APROM programs. Skipped by default
# (see skipped-special above); --include-special flashes them anyway.
# Delimiters matter: a bare "ISP" would also match RTC_Time_Display.
SPECIAL_RE = re.compile(
    r"(^|[/_])(LDROM|ISP|XOM|Secure|NonSecure|NuBL|DirectBoot|"
    r"Bootloader|Loader)([/_.]|$)",
    re.IGNORECASE)


def special_reason(rel, segments):
    """Why an image is not a standalone APROM program, or ''.

    Path names alone miss cases (ISP images live under SampleCode/ISP
    but link at LDROM 0x00100000), so segment addresses decide: a
    standalone APROM image starts at 0x00000000 and stays inside
    APROM. MultiBoot Boot1-3 (APROM offsets) and LDROM/ISP images
    fail the start-address test.
    """
    if SPECIAL_RE.search(rel):
        return "special image path (LDROM/ISP/XOM)"
    if not segments:
        return ""
    if segments[0][0] != APROM_BASE:
        return (f"first segment at 0x{segments[0][0]:08x}, "
                f"not APROM base 0x{APROM_BASE:08x}")
    end = max(addr + len(data) for addr, data in segments)
    if end > APROM_BASE + APROM_SIZE:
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
           "--flm", "M251_AP_256.FLM",
           "--frequency", str(args.frequency),
           "--host", args.host]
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
    lines = [f"## M251 deploy results (context={args.context}, "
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
    ap.add_argument("--artifacts-dir", required=True,
                    help="root of the downloaded firmware-artifacts tree")
    ap.add_argument("--pack", required=True, help="NuMicroM23_DFP .pack")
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
                                                     "100.67.155.22"))
    ap.add_argument("--uart-port", type=int, default=1234)
    ap.add_argument("--target", default="m252kg6ae")
    ap.add_argument("--frequency", type=int, default=2000000)
    ap.add_argument("--flash-timeout", type=int, default=300)
    ap.add_argument("--results-json", default="deploy-results.json")
    ap.add_argument("--summary-md", default="deploy-summary.md")
    ap.add_argument("--include-special", action="store_true",
                    help="also flash special images (LDROM/ISP/XOM and "
                         "non-APROM-base images); default: skip "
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
                                       _load(str(b))))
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
                reason = special_reason(rel, load_image(str(b)))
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
            size, span = 0, APROM_SIZE + 1
            print(f"--- hex parse failed: {exc}", flush=True)
        reason = special_reason(rel, segments)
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
        if size == 0 or span > APROM_SIZE:
            rec.update(status="skipped",
                       detail=f"image span {span} outside APROM 256 KB")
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
