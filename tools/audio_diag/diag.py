"""Fixed-MIDI / SysEx-marker audio glitch diagnostic.

Firmware contract:
  F0 7D 4D 42 01 F7  -> start marker inserted into USB recording
  F0 7D 4D 42 02 F7  -> end marker inserted into USB recording

The marker is recording-only (not audible). This script records the USB mic,
finds the marker, aligns time, and reports click/glitch candidates.
"""
import argparse
import csv
import json
import os
import sys
import time
from datetime import datetime

import numpy as np
import sounddevice as sd
import soundfile as sf
import mido
import serial
from serial.tools import list_ports
from scipy.signal import correlate, find_peaks, stft
from scipy.ndimage import median_filter

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

SR = 32000
POST_MARKER = 0.30
TAIL = 0.80
SYSEX_ID = [0x7D, 0x4D, 0x42]
ONSET_WINDOW = 0.065   # Windows USB-MIDI scheduling latency observed ~40-50 ms

# Must match s_diag_marker in app_audio.c.
MARKER = np.array([
    12000, 12000, 12000, 12000, 12000, -12000, -12000, 12000,
    12000, -12000, 12000, -12000, 12000, 0, 0, 0,
    -12000, -12000, -12000, -12000, -12000, 12000, 12000, -12000,
    -12000, 12000, -12000, 12000, -12000, 0, 0, 0
], dtype=np.float64)


def list_devices():
    print('MIDI outputs:')
    for i, name in enumerate(mido.get_output_names()):
        print(f'  midi[{i}] {name}')
    print('Audio inputs:')
    for i, d in enumerate(sd.query_devices()):
        if d['max_input_channels'] > 0:
            print(f"  audio[{i}] {d['name']!r} ch={d['max_input_channels']} sr={d['default_samplerate']}")


def open_midi(hint):
    names = mido.get_output_names()
    if not names:
        raise RuntimeError('no MIDI outputs (is the Music Box enumerated?)')
    if hint:
        if hint.isdigit():
            idx = int(hint)
            if idx >= len(names):
                raise RuntimeError(f'MIDI index {idx} out of range')
            return mido.open_output(names[idx])
        matches = [n for n in names if hint.lower() in n.lower()]
        if not matches:
            raise RuntimeError(f'no MIDI output matching {hint!r}; available: {names}')
        return mido.open_output(matches[0])
    for key in ('Music Box', 'Synth', 'MIDI'):
        matches = [n for n in names if key.lower() in n.lower()]
        if matches:
            return mido.open_output(matches[0])
    return mido.open_output(names[0])


def check_audio_device(idx):
    d = sd.query_devices()[idx]
    if d['max_input_channels'] < 1:
        raise RuntimeError(f'audio device {idx} has no input')
    sd.check_input_settings(device=idx, samplerate=SR, channels=1, dtype='int16')
    return idx


def pick_audio(hint):
    if hint:
        if hint.isdigit():
            return check_audio_device(int(hint))
        matches = []
        for i, d in enumerate(sd.query_devices()):
            if d['max_input_channels'] > 0 and hint.lower() in d['name'].lower():
                matches.append(i)
        for i in matches:
            try:
                return check_audio_device(i)
            except Exception:
                pass
        raise RuntimeError(f'no 32 kHz input matching {hint!r}')
    matches = []
    for i, d in enumerate(sd.query_devices()):
        if d['max_input_channels'] > 0 and 'Music Box Synth' in d['name']:
            try:
                check_audio_device(i)
                matches.append(i)
            except Exception:
                pass
    if not matches:
        raise RuntimeError('no 32 kHz "Music Box Synth" input; use --list / --audio-device')
    return matches[0]


def open_serial(hint):
    if hint:
        p = serial.Serial(hint, 115200, timeout=0.2)
        p.dtr = True
        p.rts = True
        return p
    candidates = []
    for p in list_ports.comports():
        hwid = (p.hwid or '').upper()
        if 'MI_06' in hwid:
            candidates.append(p.device)
    if not candidates:
        raise RuntimeError('flash CDC port not found; pass --serial COMx')
    p = serial.Serial(candidates[0], 115200, timeout=0.2)
    p.dtr = True
    p.rts = True
    return p


def send_sysex(out, command):
    out.send(mido.Message('sysex', data=SYSEX_ID + [command]))


def build_sequence(pattern):
    """Fixed patterns; times are relative to the start-marker send."""
    if pattern == 'silence':
        return []
    if pattern == 'single':
        return [(POST_MARKER, 60)]
    if pattern == 'sparse':
        return [(POST_MARKER + i * 0.55, note)
                for i, note in enumerate([60, 64, 67, 72, 76])]
    if pattern == 'tail':
        return [(POST_MARKER, 60), (POST_MARKER + 0.08, 64),
                (POST_MARKER + 0.16, 67), (POST_MARKER + 0.24, 72)]
    # Default: three arpeggios, no note-off. Keep the notes above the low
    # register: low notes have a multi-second wavetable attack and would be
    # mistaken for a residual tail by the fixed-duration analysis.
    notes = [60, 64, 67, 72, 76, 79, 84, 88]
    events = []
    for cycle in range(3):
        base = POST_MARKER + cycle * 0.60
        for i, note in enumerate(notes):
            events.append((base + i * 0.045, note))
    return events


def load_midi_events(path, max_seconds):
    mid = mido.MidiFile(path)
    t = 0.0
    events = []
    for msg in mid:
        t += float(msg.time)
        if t > max_seconds:
            break
        if msg.type == 'note_on' and getattr(msg, 'velocity', 0) > 0:
            events.append((POST_MARKER + t, int(msg.note),
                           int(msg.velocity), 'on'))
        elif msg.type == 'note_off' or (msg.type == 'note_on' and
                                        getattr(msg, 'velocity', 0) == 0):
            events.append((POST_MARKER + t, int(msg.note), 0, 'off'))
    return events


def record(midi_out, audio_dev, serial_port, events, tail, seconds, score_mode=False):
    if score_mode:
        serial_port.write(b'P\n')   # start/resume the on-board score
        time.sleep(0.5)
    else:
        serial_port.write(b'S\n')   # stop the on-board score
        time.sleep(0.35)

    last_event = max((e[0] for e in events), default=POST_MARKER)
    rec = sd.rec(int(SR * seconds), samplerate=SR, channels=1,
                 dtype='int16', device=audio_dev, blocking=False)
    time.sleep(0.35)
    send_sysex(midi_out, 1)
    time.sleep(POST_MARKER)

    t_send = time.time()
    for ev in events:
        if len(ev) == 2:
            when, note = ev
            velocity, kind = 100, 'on'
        else:
            when, note, velocity, kind = ev
        delay = when - POST_MARKER - (time.time() - t_send)
        if delay > 0:
            time.sleep(delay)
        if kind == 'off':
            midi_out.send(mido.Message('note_off', note=note, velocity=0,
                                       channel=0))
        else:
            midi_out.send(mido.Message('note_on', note=note,
                                       velocity=velocity, channel=0))

    time.sleep(tail)
    send_sysex(midi_out, 2)
    sd.wait()
    # Release every note the pattern turned on (patterns intentionally hold
    # notes during capture, with no note-off, so sustained timbres would
    # otherwise keep sounding on the device after the test ends).
    for note in sorted({e[1] for e in events}):
        midi_out.send(mido.Message('note_off', note=note, velocity=0,
                                   channel=0))
    note_times = [(e[0], e[1]) for e in events
                  if len(e) == 2 or e[3] == 'on']
    return rec[:, 0].astype(np.int32), note_times, last_event


def find_markers(x):
    xf = x.astype(np.float64)
    tmpl = MARKER - MARKER.mean()
    c = correlate(xf, tmpl, mode='valid', method='fft')
    energy = np.convolve(xf * xf, np.ones(len(tmpl)), mode='valid')
    denom = np.sqrt(energy * np.sum(tmpl * tmpl) + 1e-9)
    score = c / denom
    peaks, props = find_peaks(np.abs(score), height=0.60, distance=len(tmpl))
    return peaks, props.get('peak_heights', np.array([])), score


def analyze(x, start, end, note_times, last_event):
    xf = x.astype(np.float64)
    d = np.diff(xf)
    med = np.median(d)
    mad = np.median(np.abs(d - med))
    sigma = 1.4826 * mad
    thr = max(8.0 * sigma, 700.0)
    hits, _ = find_peaks(np.abs(d - med), height=thr, distance=3)

    base = median_filter(xf, size=5, mode='nearest')
    resid = xf - base
    rmed = np.median(resid)
    rmad = np.median(np.abs(resid - rmed))
    rsigma = 1.4826 * rmad
    if rsigma <= 0.0:
        rsigma = float(np.std(resid))
    rthr = max(8.0 * rsigma, 700.0)
    rhits, _ = find_peaks(np.abs(resid - rmed), height=rthr, distance=3)

    # analyze only the marked test interval, excluding both marker windows
    lo = start + len(MARKER) + 4
    hi = end - 4
    hits = hits[(hits >= lo) & (hits <= hi)]

    # Note attacks are intentional transients; keep them out of the inter-note
    # click count. The tool still reports how many were inside onset windows.
    onset = np.zeros(len(hits), dtype=bool)
    for t, _ in note_times:
        c = start + int(t * SR)
        onset |= np.abs(hits - c) <= int(0.015 * SR)
    onset_count = int(onset.sum())
    hits = hits[~onset]

    events = []
    for i in hits:
        events.append({
            'sample': int(i),
            'time_s': round(float(i - start) / SR, 6),
            'diff': int(abs(d[i] - med)),
            'phase8': int(i % 8),
            'phase64': int(i % 64),
            'phase256': int(i % 256),
        })

    peak = int(np.abs(x).max())
    clip = int(((x >= 32767) | (x <= -32768)).sum())
    rms = float(np.sqrt(np.mean(xf * xf)))

    # Envelope/noise floor after the sample attack (1.13 s) + envelope decay
    # (~0.8 s), with margin.
    tail_metrics = {}
    tail_lo = start + int((last_event + 2.3) * SR)
    tail_hi = end - 4
    if tail_hi > tail_lo + 16:
        tail = xf[tail_lo:tail_hi]
        td = np.abs(np.diff(tail))
        tail_metrics = {
            'tail_start_s': round((tail_lo - start) / SR, 3),
            'tail_end_s': round((tail_hi - start) / SR, 3),
            'tail_peak': int(np.abs(tail).max()),
            'tail_rms': round(float(np.sqrt(np.mean(tail * tail))), 2),
            'tail_maxdiff': int(td.max()) if len(td) else 0,
        }

    metrics = {
        'start_marker': int(start),
        'end_marker': int(end),
        'marker_gap_s': round((end - start) / SR, 6),
        'peak': peak,
        'clip_samples': clip,
        'rms': round(rms, 2),
        'diff_sigma': round(float(sigma), 2),
        'diff_threshold': round(float(thr), 2),
        'resid_sigma': round(float(rsigma), 2),
        'resid_threshold': round(float(rthr), 2),
        'onset_outlier_count': onset_count,
        'outlier_count': len(events),
        'outlier_phase8': [int(i) for i in np.bincount([e['phase8'] for e in events], minlength=8)] if events else [0] * 8,
        'outlier_phase64': [int(i) for i in np.bincount([e['phase64'] for e in events], minlength=64)] if events else [0] * 64,
        'outlier_phase256': [int(i) for i in np.bincount([e['phase256'] for e in events], minlength=256)] if events else [0] * 256,
        **tail_metrics,
    }
    return metrics, events, base, resid


def spectrogram_analysis(x, start, end, note_times, base_path):
    """Find vertical broadband lines: high residual energy in one STFT frame
    across most frequency bins."""
    a = start + len(MARKER) + 4
    b = end - 4
    if b <= a + 2048:
        return []
    seg = x[a:b].astype(np.float64)
    f, t, z = stft(seg, fs=SR, nperseg=1024, noverlap=896, nfft=2048,
                   boundary=None, padded=False)
    P = np.abs(z) ** 2
    S = 10.0 * np.log10(P + 1e-9)
    # Remove each bin's slowly varying background, then count positive
    # residual across the full band. A click lights up nearly every bin.
    med = median_filter(S, size=(1, 31), mode='nearest')
    R = np.maximum(S - med, 0.0)
    eps = 1e-9
    flat_raw = np.exp(np.mean(np.log(P + eps), axis=0)) / (np.mean(P, axis=0) + eps)
    Rp = np.maximum(R, eps)
    flat_res = np.exp(np.mean(np.log(Rp), axis=0)) / (np.mean(Rp, axis=0) + eps)
    total = P.sum(axis=0) + eps
    hf = f >= 6000.0
    hfscore = R[hf].mean(axis=0) if np.any(hf) else np.zeros_like(P[0])
    centroid = (f[:, None] * P).sum(axis=0) / total
    band = {}
    for name, lo, hi in (('b0_1k', 0, 1000), ('b1_4k', 1000, 4000),
                         ('b4_8k', 4000, 8000), ('b8_16k', 8000, 16000)):
        band[name] = P[(f >= lo) & (f < hi)].sum(axis=0)
    smed = np.median(hfscore)
    smad = np.median(np.abs(hfscore - smed))
    zscore = (hfscore - smed) / (1.4826 * smad + 1e-9)
    # Whole-band transient score is more forgiving for a click; use its peak
    # for detection but report both.
    bscore = R.mean(axis=0)
    bmed = np.median(bscore)
    bmad = np.median(np.abs(bscore - bmed))
    bz = (bscore - bmed) / (1.4826 * bmad + 1e-9)
    peaks, props = find_peaks(bz, height=4.0, distance=4)
    heights = props.get('peak_heights', np.array([]))
    t_rel = t + (a - start) / SR

    events = []
    for p, h in zip(peaks, heights):
        tm = float(t_rel[p])
        nearest = min(note_times, key=lambda q: abs(q[0] - tm), default=None)
        dt = abs(nearest[0] - tm) if nearest else 999.0
        row = {
            'time_s': round(tm, 6),
            'score_z': round(float(h), 2),
            'hf_score': round(float(hfscore[p]), 3),
            'flat_raw': round(float(flat_raw[p]), 4),
            'flat_res': round(float(flat_res[p]), 4),
            'centroid_hz': round(float(centroid[p]), 1),
            'nearest_note_dt_ms': round(float(dt * 1000.0), 1),
            'kind': 'note-onset' if dt <= ONSET_WINDOW else 'inter-note',
        }
        for name, v in band.items():
            row[name + '_db'] = round(float(10.0 * np.log10(v[p] + eps)), 1)
        events.append(row)

    spec_csv = base_path + '_spec.csv'
    spec_json = base_path + '_spec.json'
    fields = ['time_s', 'score_z', 'hf_score', 'flat_raw', 'flat_res',
              'centroid_hz', 'nearest_note_dt_ms', 'kind']
    fields += [name + '_db' for name in band]
    with open(spec_csv, 'w', newline='', encoding='utf-8') as fh:
        w = csv.DictWriter(fh, fieldnames=fields)
        w.writeheader()
        w.writerows(events)
    with open(spec_json, 'w', encoding='utf-8') as fh:
        json.dump({'n_fft': 2048, 'hop': 128, 'events': events}, fh, indent=2)

    fig, ax = plt.subplots(2, 1, figsize=(15, 9),
                           gridspec_kw={'height_ratios': [3, 1]}, sharex=True)
    vmin = float(np.percentile(S, 5))
    vmax = float(np.percentile(S, 99.5))
    ax[0].pcolormesh(t_rel, f, S, shading='auto', cmap='magma', vmin=vmin, vmax=vmax)
    ax[0].set_ylim(0, SR / 2)
    ax[0].set_ylabel('Hz')
    ax[0].set_title('Spectrogram: broadband vertical lines')
    for e in events:
        ax[0].axvline(e['time_s'], color='cyan', alpha=0.25, lw=0.6)
        if e['kind'] == 'inter-note':
            ax[0].axvline(e['time_s'], color='red', alpha=0.8, lw=0.8)

    ax[1].plot(t_rel, bz, lw=0.5)
    ax[1].axhline(4.0, color='r', ls='--', lw=0.6)
    ax[1].set_ylabel('broadband score z')
    ax[1].set_xlabel('time from start marker (s)')
    ax[1].set_xlim(0, min(t_rel[-1] if len(t_rel) else 1.0, 20.0))
    fig.tight_layout()
    fig.savefig(base_path + '_spec.png', dpi=120)
    plt.close(fig)
    return events


def save_outputs(x, start, end, metrics, events, base, resid, out_dir, note_times):
    os.makedirs(out_dir, exist_ok=True)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    base_path = os.path.join(out_dir, f'diag_{stamp}')
    sf.write(base_path + '.wav', x.astype(np.int16), SR)

    with open(base_path + '.json', 'w', encoding='utf-8') as f:
        json.dump(metrics, f, indent=2)
    with open(base_path + '.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=['sample', 'time_s', 'diff', 'phase8', 'phase64', 'phase256'])
        w.writeheader()
        w.writerows(events)

    t = (np.arange(len(x)) - start) / SR
    fig, ax = plt.subplots(3, 1, figsize=(14, 9), sharex=True)
    ax[0].plot(t, x, lw=0.35)
    ax[0].set_ylabel('sample')
    ax[0].set_title('USB recording aligned to SysEx marker')
    ax[0].axvline(0, color='g', ls='--', label='start marker')
    ax[0].axvline((end - start) / SR, color='m', ls='--', label='end marker')
    ax[0].legend(loc='upper right')

    ax[1].plot(t[1:], np.diff(x), lw=0.35)
    ax[1].set_ylabel('sample diff')
    for e in events:
        ax[1].axvline(e['time_s'], color='r', alpha=0.25, lw=0.5)

    ax[2].plot(t, resid, lw=0.35)
    ax[2].set_ylabel('median residual')
    ax[2].set_xlabel('time from start marker (s)')
    ax[2].set_xlim(-0.05, min(3.5, (len(x) - start) / SR))
    fig.tight_layout()
    fig.savefig(base_path + '.png', dpi=120)
    plt.close(fig)

    spectral_events = spectrogram_analysis(x, start, end, note_times, base_path)
    return base_path, spectral_events


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--midi-port', help='MIDI output name substring or index')
    ap.add_argument('--audio-device', help='audio input index/name substring')
    ap.add_argument('--serial', help='flash CDC COM port (default: auto MI_06)')
    ap.add_argument('--pattern', choices=['arp', 'silence', 'single', 'sparse', 'tail'],
                    default='arp', help='fixed MIDI test pattern')
    ap.add_argument('--midi-file', help='play an actual .mid file instead of a pattern')
    ap.add_argument('--score', action='store_true',
                    help='record the on-board SSPL player (continuous playback)')
    ap.add_argument('--max-seconds', type=float, default=10.0,
                    help='max MIDI-file / score seconds to play (default 10)')
    ap.add_argument('--tail', type=float, default=None,
                    help='seconds to record after the last MIDI event')
    ap.add_argument('--out-dir', default=os.path.join(os.path.dirname(__file__), 'out'))
    args = ap.parse_args()

    if args.list:
        list_devices()
        return 0

    midi_out = open_midi(args.midi_port)
    audio_dev = pick_audio(args.audio_device)
    ser = open_serial(args.serial)
    print(f'MIDI: {midi_out.name}')
    print(f'Audio: [{audio_dev}] {sd.query_devices()[audio_dev]["name"]}')
    print(f'Serial: {ser.port}')

    if args.score:
        events = []
        tail = args.max_seconds
        last = POST_MARKER
        seconds = max(7.0, POST_MARKER + tail + 1.2)
    elif args.midi_file:
        events = load_midi_events(args.midi_file, args.max_seconds)
        if not events:
            raise RuntimeError(f'no note_on events in first {args.max_seconds}s of {args.midi_file}')
        tail = args.tail if args.tail is not None else 1.5
        last = max(e[0] for e in events)
        seconds = max(7.0, last + tail + 1.2)
    else:
        events = build_sequence(args.pattern)
        tail = {
            'tail': 3.2, 'single': 3.6, 'sparse': 2.8,
            'silence': 1.0,
        }.get(args.pattern, 2.6)
        last = max((t for t, _ in events), default=POST_MARKER)
        seconds = max(7.0, last + tail + 1.2)
    x, note_times, last_event = record(midi_out, audio_dev, ser, events, tail,
                                       seconds, score_mode=args.score)
    peaks, heights, score = find_markers(x)
    if len(peaks) < 1:
        print('ERROR: marker not found; top correlation peaks absent.')
        print('score max:', float(np.max(score)))
        # Still save raw recording for inspection.
        os.makedirs(args.out_dir, exist_ok=True)
        sf.write(os.path.join(args.out_dir, 'marker_missing.wav'), x.astype(np.int16), SR)
        return 2

    start = int(peaks[0])
    end = int(peaks[-1]) if len(peaks) >= 2 else len(x) - 1
    print('marker candidates:', [(int(p), round(float(h), 3)) for p, h in zip(peaks[:8], heights[:8])])
    metrics, events, base, resid = analyze(x, start, end, note_times, last_event)
    paths, spectral_events = save_outputs(x, start, end, metrics, events, base,
                                          resid, args.out_dir, note_times)

    print(json.dumps({k: v for k, v in metrics.items()
                      if k not in ('outlier_phase64', 'outlier_phase256')}, indent=2))
    print('first outliers:', events[:20])
    inter = [e for e in spectral_events if e['kind'] == 'inter-note']
    print('spectral lines total/inter-note:', len(spectral_events), len(inter))
    print('top spectral lines:', sorted(spectral_events, key=lambda e: e['score_z'],
                                        reverse=True)[:15])
    print('saved:', paths + '.wav', paths + '.json', paths + '.csv',
          paths + '.png', paths + '_spec.png')
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except Exception as e:
        print(f'ERROR: {e}', file=sys.stderr)
        raise
