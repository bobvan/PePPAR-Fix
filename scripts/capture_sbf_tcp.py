#!/usr/bin/env python3
"""capture_sbf_tcp — long-running SBF capture from a Septentrio TCP stream.

Written for the GNSSDO+ (mosaic-T) side of the externally-clocked-receiver
comparison (dayplan I-081901-blog): log raw observations for many hours so
they can be converted to RINEX and post-processed alongside a second
receiver on the same antenna.

Reconnects on drop rather than dying, because a 24 h capture that ends
silently at hour 3 is worse than no capture — you only find out afterwards.
Every reconnect is logged with a timestamp so gaps are visible in the record
instead of being papered over.

Rotates hourly (UTC) so a partial run still yields usable whole hours, and
so a converter can be pointed at one hour without reading the whole file.

    capture_sbf_tcp.py --host 10.168.13.196 --port 28800 \\
        --out-dir data/gnssdo --prefix gnssdo --hours 24
"""

from __future__ import annotations

import argparse
import os
import socket
import sys
import time
from datetime import datetime, timezone


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--host", required=True)
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--prefix", default="sbf")
    ap.add_argument("--hours", type=float, default=24.0,
                    help="stop after this many hours (0 = run forever)")
    ap.add_argument("--stall-timeout", type=float, default=60.0,
                    help="reconnect if no bytes arrive for this long")
    args = ap.parse_args(argv)

    os.makedirs(args.out_dir, exist_ok=True)
    deadline = time.time() + args.hours * 3600 if args.hours > 0 else None
    cur_hour = None
    fh = None
    total = 0
    reconnects = 0

    def log(msg: str) -> None:
        print(f"{datetime.now(timezone.utc):%Y-%m-%d %H:%M:%S} {msg}",
              flush=True)

    log(f"start: {args.host}:{args.port} -> {args.out_dir}/{args.prefix}-*.sbf"
        f"  hours={args.hours}")
    try:
        while deadline is None or time.time() < deadline:
            try:
                s = socket.create_connection((args.host, args.port), timeout=15)
                s.settimeout(5)
                log("connected")
            except OSError as e:
                log(f"connect failed ({e}); retry in 10 s")
                time.sleep(10)
                reconnects += 1
                continue

            last_data = time.time()
            try:
                while deadline is None or time.time() < deadline:
                    try:
                        chunk = s.recv(65536)
                    except socket.timeout:
                        if time.time() - last_data > args.stall_timeout:
                            log("stalled — reconnecting")
                            break
                        continue
                    if not chunk:
                        log("peer closed — reconnecting")
                        break
                    last_data = time.time()

                    utc = datetime.now(timezone.utc)
                    hour_key = utc.strftime("%Y%m%d-%H")
                    if hour_key != cur_hour:
                        if fh is not None:
                            fh.close()
                        path = os.path.join(
                            args.out_dir, f"{args.prefix}-{hour_key}.sbf")
                        fh = open(path, "ab")
                        cur_hour = hour_key
                        log(f"rotate -> {os.path.basename(path)}")
                    fh.write(chunk)
                    fh.flush()
                    total += len(chunk)
            finally:
                try:
                    s.close()
                except OSError:
                    pass
            reconnects += 1
    except KeyboardInterrupt:
        log("interrupted")
    finally:
        if fh is not None:
            fh.close()
        log(f"done: {total} bytes, {reconnects} reconnect(s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
