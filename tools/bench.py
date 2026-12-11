"""On-target synth benchmark reader (SYNTH_BENCH build).

Standard bench flow:
  1. cmake --preset xc32-600 -DSYNTH_BENCH=ON
     cmake --build --preset xc32-600
  2. tools/program.bat
  3. python tools/bench.py            -> prints bench=<synth>/<decay>

The benchmark runs at boot and is bank-independent: POLY_NUM voices are wired
by hand to a small synthetic PCM loop, so the number is comparable across
firmware/bank changes.  `synth` = CP0 counts per output sample with POLY_NUM
voices (CP0 clock = SYSCLK/2); lower is faster.  A/B the same way for any hot-
loop change (e.g. 4x unroll): flash each build, run this, compare.

Options:
  --command C   raw flash-shell command to send (default "D")
  --port COMx   force a port (otherwise auto-detect the MI_06 flash CDC)
  --repeat N    send the command N times and report min/median of `synth`
  --raw         print the raw reply
"""
import argparse
import re
import sys
import time

import serial
from serial.tools import list_ports

VIDPID = "VID:PID=04D8:0059"
READ_TIMEOUT = 0.8


def candidate_ports():
    ports = [p for p in list_ports.comports() if VIDPID in p.hwid.upper().replace(" ", "")]
    # MI_06 (flash CDC) is the LAST interface, so its LOCATION ends in ":x.6".
    ports.sort(key=lambda p: 0 if p.hwid.lower().rstrip().endswith("x.6") else 1)
    return ports


def send(dev, command, timeout=READ_TIMEOUT):
    try:
        s = serial.Serial(dev, 115200, timeout=timeout, write_timeout=timeout)
    except Exception:
        return None
    try:
        s.dtr = True
        time.sleep(0.15)
        s.reset_input_buffer()
        s.write((command + "\n").encode("ascii"))
        time.sleep(timeout)
        return s.read_all().decode("ascii", "replace")
    finally:
        try:
            s.close()
        except Exception:
            pass


def find_flash_cdc(command, timeout):
    for p in candidate_ports():
        d = send(p.device, command, timeout)
        if d and ("DMA=" in d or "bench=" in d):
            return p.device, d
    return None, None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--command", default="D")
    ap.add_argument("--port", default=None)
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--raw", action="store_true")
    ap.add_argument("--timeout", type=float, default=READ_TIMEOUT)
    args = ap.parse_args()

    reply = None
    dev = None
    if args.port:
        dev = args.port
        reply = send(dev, args.command, args.timeout)
    else:
        dev, reply = find_flash_cdc(args.command, args.timeout)
    if reply is None:
        sys.exit("no response (is the device connected / flash CDC present?)")
    if args.raw or args.repeat <= 1:
        print(f"[{dev}] {reply.strip()}")

    synths = [int(m.group(1)) for m in re.finditer(r"bench=(\d+)/", reply)]
    if args.repeat > 1:
        vals = []
        for _ in range(args.repeat):
            r = send(dev, args.command, args.timeout)
            if not r:
                continue
            m = re.search(r"bench=(\d+)/", r)
            if m:
                vals.append(int(m.group(1)))
        if vals:
            vals.sort()
            med = vals[len(vals) // 2]
            print(f"bench synth: n={len(vals)} min={vals[0]} median={med} "
                  f"max={vals[-1]} counts/sample")
        return

    m = re.search(r"bench=(\d+)/(\d+)", reply)
    if m:
        print(f"bench synth={m.group(1)} decay={m.group(2)} counts/sample "
              f"(CP0=SYSCLK/2, {len(synths) and 'POLY voices' or ''})")


if __name__ == "__main__":
    main()
