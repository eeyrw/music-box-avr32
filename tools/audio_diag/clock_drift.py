#!/usr/bin/env python3
"""Long-run USB Audio clock-drift experiment.

Keeps the AVR32 UAC1 microphone streaming through direct ALSA (`hw:1,0`) for
N seconds and periodically reads the firmware's asynchronous packet-size
counters over the CDC ACM port:

    UAC drop=.. under=.. pkt=.. epfail=.. lvl=.. en=.. p31=.. p32=.. p33=..

p31/p32/p33 are the number of 31/32/33-sample isochronous IN packets.  Over a
long run the *net* (p33 - p31) is the number of extra samples the device had to
send to track the host's 1 ms USB SOF, i.e. the board-vs-PC clock difference.
Individual p31/p33 counts also include ring-level/jitter corrections, so the
summary reports both the raw event counts and the net drift.

Usage:
    # stop PipeWire/WirePlumber first so hw:1,0 is free
    .venv-linux/bin/python tools/audio_diag/clock_drift.py \
        --seconds 1800 --interval 30 \
        --out tools/audio_diag/out/clock_drift_30min.csv
"""
from __future__ import annotations

import argparse
import csv
import datetime as _dt
import os
import re
import subprocess
import sys
import time

import serial

UAC_RE = re.compile(
    r"UAC drop=(\d+) under=(\d+) pkt=(\d+) epfail=(\d+) "
    r"lvl=(\d+) en=(\d+) p31=(\d+) p32=(\d+) p33=(\d+)")

FIELDS = ("drop", "under", "pkt", "epfail", "lvl", "en",
          "p31", "p32", "p33")


def query_stats(port: str, attempts: int = 5) -> dict | None:
    """Send 'C' on the CDC console and return one parsed UAC line."""
    with serial.Serial(port, 115200, timeout=0.2) as ser:
        for _ in range(attempts):
            ser.reset_input_buffer()
            ser.write(b"C")
            ser.flush()
            deadline = time.monotonic() + 1.0
            buf = b""
            while time.monotonic() < deadline:
                chunk = ser.read(256)
                if not chunk:
                    continue
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    match = UAC_RE.search(line.decode("ascii", "replace"))
                    if match:
                        return dict(zip(FIELDS, (int(x) for x in match.groups())))
            time.sleep(0.2)
    return None


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=1800.0,
                        help="stream duration (default 1800 = 30 min)")
    parser.add_argument("--interval", type=float, default=30.0,
                        help="CDC sampling interval in seconds (default 30)")
    parser.add_argument("--device", default="hw:1,0",
                        help="ALSA capture device (default hw:1,0)")
    parser.add_argument("--cdc", default="/dev/ttyACM1",
                        help="CDC ACM console tty (default /dev/ttyACM1)")
    parser.add_argument("--out", default=None,
                        help="CSV output path")
    args = parser.parse_args()

    stamp = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path = args.out or "tools/audio_diag/out/clock_drift_%s.csv" % stamp
    os.makedirs(os.path.dirname(out_path) or ".", exist_ok=True)
    summary_path = os.path.splitext(out_path)[0] + "_summary.txt"

    # Keep arecord alive well past the measurement window: the final counter
    # read must happen while alt 1 is still selected, otherwise the host may
    # close/reopen the interface and reset the firmware counters.
    arecord = [
        "arecord", "-D", args.device, "-f", "S16_LE", "-r", "32000",
        "-c", "1", "-t", "raw", "-d", str(int(args.seconds) + 120),
        "/dev/null",
    ]
    # Snapshot the enable counter before opening the stream.  The firmware
    # resets p31/p32/p33/pkt when the host selects alt 1, so we must wait for
    # en to increase instead of trusting counters left over from a previous
    # stream.
    pre = query_stats(args.cdc)
    if pre is None:
        print("cannot read CDC stats before starting", flush=True)
        return 2
    pre_en = pre["en"]
    print("pre-stream pkt=%d en=%d" % (pre["pkt"], pre_en), flush=True)

    print("ALSA:", " ".join(arecord), flush=True)
    proc = subprocess.Popen(arecord, stdout=subprocess.DEVNULL,
                            stderr=subprocess.PIPE, text=True)

    t0 = None
    base = None
    last = None
    rows = []
    aborted = None

    try:
        # Wait for the host to select alt 1 and the first packets to flow.
        wait_start = time.monotonic()
        while time.monotonic() - wait_start < 15.0:
            if proc.poll() is not None:
                err = proc.stderr.read() if proc.stderr else ""
                print("arecord exited during startup rc=%d\n%s" %
                      (proc.returncode, err), flush=True)
                return 2
            st = query_stats(args.cdc)
            if st and st["en"] > pre_en and st["pkt"] > 0:
                base = st
                t0 = time.monotonic()
                last = st
                break
            time.sleep(0.5)
        if base is None or t0 is None:
            print("no new UAC stream seen (en did not increase from %d)"
                  % pre_en, flush=True)
            return 3

        print("baseline pkt=%d p31=%d p32=%d p33=%d en=%d lvl=%d"
              % (base["pkt"], base["p31"], base["p32"], base["p33"],
                 base["en"], base["lvl"]), flush=True)

        while True:
            now = time.monotonic()
            remaining = args.seconds - (now - t0)
            if remaining <= 0:
                break
            if proc.poll() is not None:
                aborted = "arecord exited early rc=%d" % proc.returncode
                print(aborted, flush=True)
                break

            # Sleep exactly up to the next sample / the end of the window.
            time.sleep(min(args.interval, remaining))

            st = query_stats(args.cdc)
            if st is None:
                print("WARN: no CDC reply at %.1fs" % (time.monotonic() - t0),
                      flush=True)
                continue

            elapsed = time.monotonic() - t0
            if st["pkt"] < last["pkt"] or st["en"] != last["en"]:
                aborted = ("counter reset at %.1fs: pkt %d -> %d, en %d -> %d"
                           % (elapsed, last["pkt"], st["pkt"],
                              last["en"], st["en"]))
                print("ABORT:", aborted, flush=True)
                break

            row = {
                "elapsed_s": round(elapsed, 3),
                "pkt": st["pkt"],
                "p31": st["p31"],
                "p32": st["p32"],
                "p33": st["p33"],
                "net": st["p33"] - st["p31"],
                "lvl": st["lvl"],
                "en": st["en"],
                "drop": st["drop"],
                "under": st["under"],
                "epfail": st["epfail"],
            }
            rows.append(row)
            last = st
            print("t=%7.1fs pkt=%7d p31=%6d p33=%6d net=%+6d lvl=%4d "
                  "drop=%d under=%d epfail=%d"
                  % (elapsed, st["pkt"], st["p31"], st["p33"],
                     st["p33"] - st["p31"], st["lvl"], st["drop"],
                     st["under"], st["epfail"]), flush=True)

        # Final read while the stream is still alive.  If the host already
        # closed/reopened the interface, fall back to the last good sample.
        final = query_stats(args.cdc) if not aborted else None
        if final is None or final["en"] != last["en"] or final["pkt"] < last["pkt"]:
            if final is not None:
                print("WARN: final counters reset; using last good sample",
                      flush=True)
            final = last

        # Stop arecord after the final read.
        if proc.poll() is None:
            proc.terminate()
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=5)

        elapsed = time.monotonic() - t0
        dpkt = final["pkt"] - base["pkt"]
        dp31 = final["p31"] - base["p31"]
        dp32 = final["p32"] - base["p32"]
        dp33 = final["p33"] - base["p33"]
        dsamples = 31 * dp31 + 32 * dp32 + 33 * dp33
        net = dp33 - dp31

        if dpkt > 0:
            avg = dsamples / dpkt
            ppm = (avg - 32.0) / 32.0 * 1e6
            host_sof = dpkt / elapsed
            board_if_host_1k = avg * 1000.0
            host_if_board_32k = 32000.0 / avg
        else:
            avg = ppm = host_sof = board_if_host_1k = host_if_board_32k = 0.0

        summary = [
            "clock_drift experiment",
            "csv: %s" % out_path,
            "duration_s: %.3f" % elapsed,
            "samples: pkt=%d p31=%d p32=%d p33=%d" % (dpkt, dp31, dp32, dp33),
            "total_samples: %d" % dsamples,
            "net_extra_samples (p33-p31): %+d" % net,
            "net_extra_per_hour: %+.2f" % (net / elapsed * 3600.0 if elapsed else 0),
            "p31_per_hour: %.1f  p33_per_hour: %.1f"
            % (dp31 / elapsed * 3600.0 if elapsed else 0,
               dp33 / elapsed * 3600.0 if elapsed else 0),
            "average_samples_per_frame: %.6f" % avg,
            "drift_vs_32_samples_per_frame_ppm: %+.3f" % ppm,
            "host_SOF_hz_from_wallclock: %.6f" % host_sof,
            "host_SOF_if_board_is_exactly_32000Hz: %.6f" % host_if_board_32k,
            "board_rate_if_host_is_exactly_1000Hz: %.6f" % board_if_host_1k,
            "final ring level: %d" % final["lvl"],
            "drop=%d under=%d epfail=%d en=%d"
            % (final["drop"], final["under"], final["epfail"], final["en"]),
        ]
        if aborted:
            summary.append("ABORTED: " + aborted)

        with open(out_path, "w", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys())
                                    if rows else ["elapsed_s"])
            writer.writeheader()
            writer.writerows(rows)

        with open(summary_path, "w") as handle:
            handle.write("\n".join(summary) + "\n")

        print("SUMMARY_BEGIN", flush=True)
        for line in summary:
            print(line, flush=True)
        print("SUMMARY_END", flush=True)
        return 0 if not aborted else 5
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()


if __name__ == "__main__":
    raise SystemExit(main())
