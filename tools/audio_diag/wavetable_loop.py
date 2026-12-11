"""Inspect the piano sample's loop seam.

Usage:
  .venv\\Scripts\\python.exe tools\\audio_diag\\wavetable_loop.py
"""
import argparse
import re
from pathlib import Path

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--source', default='WaveTableSynthesizer/WaveTable.c')
    args = ap.parse_args()

    p = Path(args.source)
    src = p.read_text(encoding='utf-8')
    body = src.split('const int16_t WaveTable', 1)[1].split('=', 1)[1].split(';', 1)[0]
    w = np.array([int(x) for x in re.findall(r'-?\d+', body)], dtype=np.int32)

    len_samples = 36747
    loop_len = 544
    attack_len = 36203
    start = len_samples - loop_len
    print('values', len(w), 'attack', attack_len, 'loop', loop_len,
          'loop_start', start, 'loop_end', len_samples - 1)
    print('first', list(map(int, w[:16])))
    print('loop_start values', list(map(int, w[start:start + 8])))
    print('loop_end values', list(map(int, w[len_samples - 8:len_samples])))
    seam = int(w[start]) - int(w[len_samples - 1])
    print('seam_value_jump', seam)
    print('derivative_before', int(w[len_samples - 1] - w[len_samples - 2]),
          'after', int(w[start + 1] - w[start]))
    print('max_abs_diff_loop', int(np.max(np.abs(np.diff(w[start - 2:len_samples + 1])))))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
