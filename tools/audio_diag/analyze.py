"""Offline research analysis for a diag recording.

Usage:
  .venv\\Scripts\\python.exe tools\\audio_diag\\analyze.py --base tools/audio_diag/out/diag_...
  ... --librosa
"""
import argparse
import csv
import json
import os
import sys
from datetime import datetime

import numpy as np
import soundfile as sf
from scipy.signal import stft
from scipy.ndimage import median_filter

SR = 32000
MARKER_LEN = 32


def normalize_base(path):
    if path.endswith('.wav'):
        return path[:-4]
    if path.endswith('.json'):
        return path[:-5]
    if path.endswith('_spec.csv'):
        return path[:-9]
    return path


def load(base):
    meta = json.load(open(base + '.json', encoding='utf-8'))
    x, fs = sf.read(base + '.wav', dtype='int16')
    x = x.astype(np.float64)
    a = int(meta['start_marker']) + MARKER_LEN + 4
    b = int(meta['end_marker']) - 4
    return x, fs, meta, a, b


def frame_features(y):
    f, t, z = stft(y, fs=SR, nperseg=1024, noverlap=896, nfft=2048,
                   boundary=None, padded=False)
    p = np.abs(z) ** 2
    s = 10.0 * np.log10(p + 1e-9)
    med = median_filter(s, size=(1, 31), mode='nearest')
    r = np.maximum(s - med, 0.0)
    eps = 1e-9
    flat_raw = np.exp(np.mean(np.log(p + eps), axis=0)) / (np.mean(p, axis=0) + eps)
    rp = np.maximum(r, eps)
    flat_res = np.exp(np.mean(np.log(rp), axis=0)) / (np.mean(rp, axis=0) + eps)
    total = p.sum(axis=0) + eps
    cent = (f[:, None] * p).sum(axis=0) / total
    bands = {}
    for name, lo, hi in (('b0_1k', 0, 1000), ('b1_4k', 1000, 4000),
                         ('b4_8k', 4000, 8000), ('b8_16k', 8000, 16000)):
        bands[name] = p[(f >= lo) & (f < hi)].sum(axis=0)
    hf = r[f >= 6000].mean(axis=0)
    return f, t, p, r, flat_raw, flat_res, cent, bands, hf


def event_table(base, f, t, flat_raw, flat_res, cent, bands, hf, a, start):
    rows = []
    csv_path = base + '_spec.csv'
    if os.path.exists(csv_path):
        events = list(csv.DictReader(open(csv_path, encoding='utf-8')))
    else:
        events = []
    for e in events:
        tm = float(e['time_s'])
        j = int(np.argmin(np.abs(t + (a - start) / SR - tm)))
        row = dict(e)
        row['flat_raw'] = round(float(flat_raw[j]), 5)
        row['flat_res'] = round(float(flat_res[j]), 5)
        row['centroid_hz'] = round(float(cent[j]), 1)
        row['hf_score'] = round(float(hf[j]), 3)
        for name, v in bands.items():
            row[name + '_db'] = round(float(10 * np.log10(v[j] + 1e-9)), 1)
        rows.append(row)
    return rows


def librosa_audit(y, start, end, max_anoms=20):
    try:
        import librosa
        from sklearn.ensemble import IsolationForest
        from sklearn.preprocessing import StandardScaler
    except Exception as e:
        return {'error': str(e)}

    a = start + MARKER_LEN + 4
    b = end - 4
    seg = (y[a:b] / 32768.0).astype(np.float32)
    S = np.abs(librosa.stft(seg, n_fft=1024, hop_length=128))
    H, P = librosa.decompose.hpss(S)
    flat = librosa.feature.spectral_flatness(S=S, power=2.0)[0]
    cent = librosa.feature.spectral_centroid(S=S, sr=SR)[0]
    bw = librosa.feature.spectral_bandwidth(S=S, sr=SR)[0]
    roll = librosa.feature.spectral_rolloff(S=S, sr=SR, roll_percent=0.9)[0]
    rms = librosa.feature.rms(S=S, frame_length=1024)[0]
    perc = np.sqrt(np.mean(np.abs(P) ** 2, axis=0))
    t = librosa.frames_to_time(np.arange(S.shape[1]), sr=SR, hop_length=128)

    # Do not let leading/trailing silence win the anomaly score.
    ok = rms > 1e-4
    X = np.vstack([flat, cent / SR, bw / SR, roll / SR,
                   np.log10(perc + 1e-9)]).T[ok]
    scaler = StandardScaler()
    Xs = scaler.fit_transform(X)
    iso = IsolationForest(contamination=0.02, random_state=0).fit(Xs)
    score = -iso.score_samples(Xs)
    ok_inds = np.where(ok)[0]
    inds = ok_inds[np.argsort(score)[-max_anoms:][::-1]]
    anomalies = []
    for i in inds:
        anomalies.append({
            'time_s': round(float(t[i]), 4),
            'iso_score': round(float(score[np.where(ok_inds == i)[0][0]]), 3),
            'flatness': round(float(flat[i]), 5),
            'centroid_hz': round(float(cent[i]), 1),
            'bandwidth_hz': round(float(bw[i]), 1),
            'rolloff_hz': round(float(roll[i]), 1),
            'percussive': round(float(perc[i]), 5),
        })
    return {
        'frames': int(S.shape[1]),
        'flatness_max': round(float(flat.max()), 6),
        'anomalies': anomalies,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--base', required=True, help='diag base path (without .wav)')
    ap.add_argument('--librosa', action='store_true', help='HPSS + IsolationForest')
    ap.add_argument('--out', help='output analysis JSON path')
    args = ap.parse_args()

    base = normalize_base(args.base)
    x, fs, meta, a, b = load(base)
    start = int(meta['start_marker'])
    end = int(meta['end_marker'])
    y = x[a:b]
    f, t, p, r, flat_raw, flat_res, cent, bands, hf = frame_features(y)
    rows = event_table(base, f, t, flat_raw, flat_res, cent, bands, hf, a, start)

    print('base', base)
    print('frames', len(t), 'marker_gap_s', round((end - start) / SR, 3))
    print('inter-note:')
    for row in rows:
        if row.get('kind') == 'inter-note':
            print(row)
    print('top flat_res:')
    for row in sorted(rows, key=lambda q: float(q.get('flat_res', '0')), reverse=True)[:10]:
        print(row)

    report = {
        'base': base,
        'sr': fs,
        'start_marker': start,
        'end_marker': end,
        'events': rows,
    }
    if args.librosa:
        report['librosa'] = librosa_audit(x, start, end)
        print('librosa:', json.dumps(report['librosa'], indent=2)[:4000])

    out = args.out or (base + '_research.json')
    with open(out, 'w', encoding='utf-8') as fh:
        json.dump(report, fh, indent=2)
    print('saved', out)
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except Exception as e:
        print(f'ERROR: {e}', file=sys.stderr)
        raise
