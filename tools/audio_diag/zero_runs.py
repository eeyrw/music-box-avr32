"""Find continuous exact-zero runs in diag recordings.

Usage:
  .venv\\Scripts\\python.exe tools\\audio_diag\\zero_runs.py --base tools/audio_diag/out/diag_...
  .venv\\Scripts\\python.exe tools\\audio_diag\\zero_runs.py --all
"""
import argparse
import csv
import glob
import json
import os

import numpy as np
import soundfile as sf

SR = 32000


def analyze_base(base):
    if not os.path.exists(base + '.wav') or not os.path.exists(base + '.json'):
        return
    meta = json.load(open(base + '.json', encoding='utf-8'))
    x, fs = sf.read(base + '.wav', dtype='int16')
    x = x.astype(np.int32)
    start = int(meta.get('start_marker', 0))
    end = int(meta.get('end_marker', len(x)))
    z = (x == 0).astype(np.int8)
    d = np.diff(np.r_[0, z, 0])
    starts = np.where(d == 1)[0]
    stops = np.where(d == -1)[0]
    rows = []
    for a, b in zip(starts, stops):
        if a < start or b > end:
            continue
        n = int(b - a)
        if n < 4:
            continue
        pre = int(x[a - 1]) if a else 0
        post = int(x[b]) if b < len(x) else 0
        # Context decides whether a zero run is digital silence (quiet intro,
        # note gap) or a suspicious dropout inside active audio.
        c0 = max(0, a - 1000)
        c1 = min(len(x), b + 1000)
        ctx = x[c0:c1]
        ctx_peak = int(np.abs(ctx).max()) if len(ctx) else 0
        ctx_rms = float(np.sqrt(np.mean(ctx.astype(np.float64) ** 2))) if len(ctx) else 0.0
        active = ctx_peak > 500
        abrupt_in = (a > 0 and x[a - 1] != 0)
        abrupt_out = (b < len(x) and x[b] != 0)
        rows.append({
            'start_sample': int(a),
            'end_sample': int(b),
            'time_s': round((a - start) / fs, 6),
            'length_samples': n,
            'length_ms': round(n * 1000.0 / fs, 3),
            'pre': pre,
            'post': post,
            'ctx_peak': ctx_peak,
            'ctx_rms': round(ctx_rms, 2),
            'active': int(active),
            'abrupt_in': int(abrupt_in),
            'abrupt_out': int(abrupt_out),
        })
    out = base + '_zeros.csv'
    with open(out, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()) if rows else
                           ['start_sample', 'end_sample', 'time_s',
                            'length_samples', 'length_ms', 'pre', 'post',
                            'ctx_peak', 'ctx_rms', 'active',
                            'abrupt_in', 'abrupt_out'])
        w.writeheader()
        w.writerows(rows)
    print(os.path.basename(base), 'zero_runs>=4', len(rows), 'saved', out)
    for r in sorted(rows, key=lambda q: q['length_samples'], reverse=True)[:12]:
        print(' ', r)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--base')
    ap.add_argument('--all', action='store_true')
    args = ap.parse_args()
    if args.all:
        for wav in sorted(glob.glob(os.path.join(os.path.dirname(__file__), 'out', '*.wav'))):
            analyze_base(wav[:-4])
    elif args.base:
        analyze_base(args.base[:-4] if args.base.endswith('.wav') else args.base)
    else:
        ap.error('use --base or --all')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
