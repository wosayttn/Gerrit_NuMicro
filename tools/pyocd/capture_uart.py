#!/usr/bin/env python3
"""Capture target MCU UART output via the DAP board's TCP2UART bridge.

Connects to <host>:1234 and records everything the target prints for
--duration seconds, writing raw bytes to --output and echoing decoded
text to stdout. Start it before flashing/resetting the target so the
boot print is not missed (the bridge also buffers, but do not rely on
it).

Usage:
  capture_uart.py [--host 100.100.67.5] [--port 1234]
                  [--duration 15] [--output uart.log]
"""
import argparse
import os
import socket
import sys
import time


def connect(host, port, timeout=15.0):
    if os.environ.get("DAPLINK_TUNNEL_PROXY") == "1":
        from elaphurelink_pyocd import _connect_via_tunnel
        return _connect_via_tunnel(host, port, timeout)
    return socket.create_connection((host, port), timeout=timeout)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=os.environ.get("DAPLINK_HOST",
                                                     "100.100.67.5"))
    ap.add_argument("--port", type=int, default=1234)
    ap.add_argument("--duration", type=float, default=15.0)
    ap.add_argument("--output", default="uart.log")
    args = ap.parse_args()

    sock = connect(args.host, args.port)
    print(f"connected to TCP2UART {args.host}:{args.port}, "
          f"capturing {args.duration:.0f}s", flush=True)
    sock.settimeout(1.0)
    deadline = time.monotonic() + args.duration
    data = bytearray()
    # Write incrementally and stop cleanly on SIGTERM so the log file
    # is complete even when the workflow kills the capture process.
    import signal
    stop = False

    def _stop(signum, frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)
    with open(args.output, "wb") as out:
        while not stop and time.monotonic() < deadline:
            try:
                chunk = sock.recv(4096)
            except socket.timeout:
                continue
            if not chunk:
                print("bridge closed connection", flush=True)
                break
            data += chunk
            out.write(chunk)
            out.flush()
            sys.stdout.write(chunk.decode(errors="replace"))
            sys.stdout.flush()
    sock.close()
    print(f"\ncaptured {len(data)} bytes -> {args.output}", flush=True)


if __name__ == "__main__":
    main()
