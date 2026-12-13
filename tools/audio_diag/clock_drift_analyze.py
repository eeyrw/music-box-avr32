#!/usr/bin/env python3
"""Analyze a clock_drift.py CSV and estimate board-vs-PC clock drift.

The firmware's p31/p33 counters include startup/PI settling and per-frame
jitter.  For the long-term clock difference we use the net extra samples
(p33 - p31) and fit a line over the last part of the run, while also reporting
the raw per-interval deltas so bursts are visible.
"""
from __future__ import annotations

import argparse
import csv
import statistics
import sys


def linfit(xs, ys):
    n = len(xs)
    if n < 2:
        return 0.0, ys[0] if ys else 0.0
    mx = sum(xs) / n
    my = sum(ys) / n
    denom = sum((x - mx) ** 2 for x in xs)
    if denom == 0:
        return 0.0, my
    slope = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / denom
    return slope, my - slope * mx


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("csv")
    parser.add_argument("--skip-seconds", type=float, default=600.0,
                        help="ignore the first N seconds for the long-term fit")
    args = parser.parse_args()

    rows = []
    with open(args.csv, newline="") as handle:
        for row in csv.DictReader(handle):
            rows.append({k: (float(v) if k == "elapsed_s" else int(v))
                         for k, v in row.items()})
    if not rows:
        print("empty CSV")
        return 1

    # Per-interval deltas show whether net moves smoothly or in bursts.
    print("interval deltas (elapsed, frames, p31, p33, net, ring level):")
    prev = None
    for row in rows:
        if prev is None:
            prev = row
            continue
        dt = row["elapsed_s"] - prev["elapsed_s"]
        dpkt = row["pkt"] - prev["pkt"]
        dp31 = row["p31"] - prev["p31"]
        dp33 = row["p33"] - prev["p33"]
        if dpkt <= 0 or dt <= 0:
            print("  reset/gap near %.1fs" % row["elapsed_s"])
            prev = row
            continue
        print("  %7.1fs  frames=%5d  p31=%4d  p33=%4d  net=%+4d  "
              "avg=%.4f  lvl=%4d"
              % (row["elapsed_s"], dpkt, dp31, dp33, dp33 - dp31,
                 32.0 + (dp33 - dp31) / dpkt, row["lvl"]))
        prev = row

    first = rows[0]
    last = rows[-1]
    elapsed = last["elapsed_s"] - first["elapsed_s"]
    dpkt = last["pkt"] - first["pkt"]
    dp31 = last["p31"] - first["p31"]
    dp33 = last["p33"] - first["p33"]
    total = 31 * dp31 + 32 * (last["p32"] - first["p32"]) + 33 * dp33
    net = dp33 - dp31
    avg = total / dpkt if dpkt else 0.0
    ppm = (avg - 32.0) / 32.0 * 1e6
    host_sof = dpkt / elapsed if elapsed else 0.0

    print("\nwhole run: %.1fs, frames=%d, p31=%d p33=%d, net=%+d, "
          "avg=%.6f, drift=%+.3f ppm, host SOF=%.6f Hz"
          % (elapsed, dpkt, dp31, dp33, net, avg, ppm, host_sof))

    # Long-term fit: ignore the initial PI/ring settling.
    fit_rows = [r for r in rows if r["elapsed_s"] >= args.skip_seconds]
    if len(fit_rows) >= 3:
        ts = [r["elapsed_s"] for r in fit_rows]
        nets = [r["p33"] - r["p31"] for r in fit_rows]
        pkts = [r["pkt"] for r in fit_rows]
        lvls = [r["lvl"] for r in fit_rows]
        net_slope, _ = linfit(ts, nets)
        pkt_slope, _ = linfit(ts, pkts)
        lvl_slope, lvl0 = linfit(ts, lvls)
        extra_per_frame = net_slope / pkt_slope if pkt_slope else 0.0
        long_avg = 32.0 + extra_per_frame
        long_ppm = (long_avg - 32.0) / 32.0 * 1e6
        print("long-term fit (t >= %.0fs, %d samples):"
              % (args.skip_seconds, len(fit_rows)))
        print("  net extra samples/s: %+.4f  (%+.2f /hour)"
              % (net_slope, net_slope * 3600.0))
        print("  frames/s:             %.6f" % pkt_slope)
        print("  extra samples/frame:  %+.9f" % extra_per_frame)
        print("  average samples/frame:%+.6f" % long_avg)
        print("  drift:                %+.3f ppm" % long_ppm)
        print("  ring level slope:     %+.6f /s  (start fit level %.1f)"
              % (lvl_slope, lvl0))
        if pkt_slope:
            print("  host SOF if board is exactly 32000 Hz: %.6f Hz"
                  % (32000.0 / long_avg))
            print("  board rate if host SOF is exactly 1000 Hz: %.6f Hz"
                  % (long_avg * 1000.0))
    else:
        print("not enough samples after --skip-seconds for a long-term fit")
    return 0


if __name__ == "__main__":
    sys.exit(main())
