"""Compare two Music Box Synth recordings, always excluding the diag marker.

Marker removal is the DEFAULT and cannot be disabled: every analysis window
starts MARKER_GUARD samples after the end of a detected 32-sample diagnostic
marker burst (F0 7D 4D 42 01 F7) and stops before the next marker, so the
marker click never enters the RMS / spectrum comparison.

Usage:
  python tools/midi_compare.py a.wav b.wav
  python tools/midi_compare.py a.wav b.wav --skip 0.5 --len 2.0
  python tools/midi_compare.py a.wav b.wav --list

Output: per-note RMS (dBFS), spectral centroid, and the fixed-vs-reference
RMS / 1/3-octave difference so an A/B or A/A control is a single command.
"""
import argparse
import sys

import numpy as np
from scipy.io import wavfile

from midi_pitch_probe import FS, MARKER, detect_markers

MARKER_LEN = len(MARKER)
MARKER_GUARD = 8  # samples skipped after the marker burst


def load(path):
    sr, x = wavfile.read(path)
    if sr != FS:
        raise SystemExit(f"{path}: sample rate {sr} != {FS}")
    x = x.astype(np.float64)
    if x.ndim > 1:
        x = x.mean(axis=1)
    # PCM_16 -> float; already-float files are used as-is
    if np.max(np.abs(x)) > 1.5:
        x = x / 32768.0
    return x


def note_windows(path, skip, length):
    """Return one marker-excluded window per detected marker (in order)."""
    x = load(path)
    det = detect_markers(x)
    if len(det) == 0:
        raise SystemExit(
            f"{path}: no diag marker found; is this a recording with markers?"
        )
    out = []
    for i, s in enumerate(det):
        seg_start = int(s) + MARKER_LEN + MARKER_GUARD      # marker excluded
        seg_end = int(det[i + 1]) if i + 1 < len(det) else len(x)
        a = seg_start + int(skip * FS)
        b = min(seg_end, a + int(length * FS))
        if b - a >= int(0.05 * FS):
            out.append(x[a:b])
    return out, len(det)


def stats(w):
    rms = float(np.sqrt(np.mean(w * w)))
    win = np.hanning(len(w))
    X = np.abs(np.fft.rfft(w * win))
    f = np.fft.rfftfreq(len(w), 1.0 / FS)
    return rms, float((f * X).sum() / X.sum()), X, f


def third_octave_diff(A, B):
    edges = 100.0 * 2.0 ** (np.arange(0, 7.2, 1 / 3))
    ds = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        ma = (A["f"] >= lo) & (A["f"] < hi)
        mb = (B["f"] >= lo) & (B["f"] < hi)
        ea, eb = A["X"][ma].sum(), B["X"][mb].sum()
        if ea > 0 and eb > 0:
            ds.append(10 * np.log10(ea) - 10 * np.log10(eb))
    d = np.array(ds)
    return float(d.mean()), float(np.abs(d).max())


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("a")
    ap.add_argument("b")
    ap.add_argument("--skip", type=float, default=0.5,
                    help="seconds to skip after the marker end before the window")
    ap.add_argument("--len", type=float, default=2.0,
                    help="window length in seconds")
    ap.add_argument("--list", action="store_true", help="print per-note stats only")
    args = ap.parse_args()

    wa, na = note_windows(args.a, args.skip, args.len)
    wb, nb = note_windows(args.b, args.skip, args.len)
    print(f"{args.a}: markers={na} windows={len(wa)}")
    print(f"{args.b}: markers={nb} windows={len(wb)}")

    n = min(len(wa), len(wb))
    if n == 0:
        raise SystemExit("no usable note window in one of the files")
    for i in range(n):
        A, B = stats(wa[i]), stats(wb[i])
        dr = 20 * np.log10(A[0] / B[0]) if B[0] > 0 else float("nan")
        print(f"note {i}: rmsA={A[0]:.5f} ({20*np.log10(A[0]):+.2f} dBFS) "
              f"rmsB={B[0]:.5f} ({20*np.log10(B[0]):+.2f} dBFS)  "
              f"dRMS={dr:+.2f} dB  centroid {A[1]:.0f} vs {B[1]:.0f} Hz")
        if not args.list:
            mean, mx = third_octave_diff({"X": A[2], "f": A[3]},
                                         {"X": B[2], "f": B[3]})
            print(f"         1/3-oct (A-B): mean={mean:+.2f} dB  max|d|={mx:.2f} dB")


if __name__ == "__main__":
    main()
