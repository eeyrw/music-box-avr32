"""End-to-end pitch probe for the Music Box Synth over USB audio + USB MIDI.

Plays MIDI notes on the device, records the device's USB *audio input* (the
pre-volume synth tap, app_audio.c: usb_audio_record_push(comp)), and measures each
note's fundamental vs 12-TET (A4=440) in cents.

Alignment uses the firmware's SysEx diagnostic marker (F0 7D 4D 42 01 F7), which
is inserted as a fixed 32-sample pattern into the USB recording stream only.

Examples:
  python tools/midi_pitch_probe.py --list
  python tools/midi_pitch_probe.py --note 60 --dur 0.8
  python tools/midi_pitch_probe.py --keys 0-71 --step 1
"""
import argparse
import sys
import threading
import time

import numpy as np

FS = 32000
MARKER = np.array([12000, 12000, 12000, 12000, 12000, -12000, -12000, 12000,
                   12000, -12000, 12000, -12000, 12000, 0, 0, 0,
                   -12000, -12000, -12000, -12000, -12000, 12000, 12000, -12000,
                   -12000, 12000, -12000, 12000, -12000, 0, 0, 0], np.float32) / 32768.0


def note_freq(n):
    return 440.0 * 2.0 ** ((n - 69) / 12.0)


def cents(f, ref):
    return 1200.0 * np.log2(f / ref) if f > 0 else float("nan")


def find_audio_input(name_sub="music box synth"):
    import sounddevice as sd
    best = None
    for i, d in enumerate(sd.query_devices()):
        if d["max_input_channels"] <= 0 or name_sub not in d["name"].lower():
            continue
        try:
            api = sd.query_hostapis(d["hostapi"])["name"]
        except Exception:
            api = ""
        score = 0
        if "wasapi" in api.lower():
            score += 10
        if int(round(d["default_samplerate"])) == FS:
            score += 5
        if best is None or score > best[0]:
            best = (score, i, d, api)
    return best[1:] if best else (None, None, None)


def find_midi_out(name_sub="music box synth"):
    import mido
    for i, nm in enumerate(mido.get_output_names()):
        if name_sub in nm.lower():
            return i, nm
    return None, None


def f0_autocorr(x, fs, fmin, fmax):
    x = np.asarray(x, np.float64)
    x = x - x.mean()
    n = len(x)
    if n < 8 or np.max(np.abs(x)) < 1e-5:
        return None
    X = np.fft.rfft(x, 2 * n)
    ac = np.fft.irfft(X * np.conj(X))[:n]
    if ac[0] <= 0:
        return None
    ac /= ac[0]
    lo = max(2, int(fs / fmax))
    hi = min(n - 2, int(fs / fmin))
    if hi <= lo:
        return None
    k = lo + int(np.argmax(ac[lo:hi + 1]))
    if k <= 0 or k >= n - 1:
        return None
    a, b, c = ac[k - 1], ac[k], ac[k + 1]
    d = a - 2 * b + c
    delta = 0.5 * (a - c) / d if d != 0 else 0.0
    return fs / (k + delta)


def f0_fft_band(x, fs, lo_hz, hi_hz):
    x = np.asarray(x, np.float64)
    x = x - x.mean()
    n = len(x)
    if n < 16:
        return None
    w = np.hanning(n)
    nfft = 1 << int(np.ceil(np.log2(max(16, n * 4))))
    X = np.abs(np.fft.rfft(x * w, nfft))
    df = fs / nfft
    klo = max(1, int(np.floor(lo_hz / df)))
    khi = min(len(X) - 2, int(np.ceil(hi_hz / df)))
    if khi <= klo:
        return None
    k = klo + int(np.argmax(X[klo:khi + 1]))
    if k < 1 or k + 1 >= len(X):
        return None
    a, b, c = X[k - 1], X[k], X[k + 1]
    d = a - 2 * b + c
    delta = 0.5 * (a - c) / d if d != 0 else 0.0
    return (k + delta) * df


def best_window(x, fs, frac=0.7):
    n = len(x)
    L = int(min(max(0.20 * fs, int(n * frac)), n))
    if L <= 0 or L >= n:
        return x
    c = np.concatenate(([0.0], np.cumsum(np.asarray(x, np.float64) ** 2)))
    energy = c[L:] - c[:-L]
    start = int(np.argmax(energy))
    return x[start:start + L]


def detect_markers(rec, min_score=0.75):
    """Global normalized matched filter for the 32-sample diag marker.

    Returns the start indices of every marker found in the recording, sorted.
    Normalised by the local 32-sample energy so the threshold is level-invariant.
    """
    from scipy.signal import correlate
    r = np.asarray(rec, np.float64)
    m = MARKER.astype(np.float64)
    L = len(m)
    if len(r) < L:
        return np.array([], np.int64)
    c = correlate(r, m, mode="valid", method="fft")
    cs = np.concatenate(([0.0], np.cumsum(r * r)))
    eloc = cs[L:] - cs[:-L]
    score = c / np.sqrt(float(np.dot(m, m)) * np.maximum(eloc, 1e-12))
    out = []
    i = 0
    while i < len(score):
        if score[i] >= min_score:
            j = i + int(np.argmax(score[i:i + 24]))
            if score[j] >= min_score:
                out.append(j)
                i = j + L // 2
                continue
        i += 1
    return np.array(out, np.int64)


def assign_markers(marks_detected, approx, search=(4000, 30000)):
    """For each note's approx onset frame, pick the nearest detected marker in a
    forward window (the marker is rendered slightly after the MIDI is sent, so
    most of the search range is *after* approx). Returns per-note marker start
    (or None). Each marker is used at most once."""
    used = [False] * len(marks_detected)
    out = []
    for a in approx:
        best_i, best_d = None, None
        for i, s in enumerate(marks_detected):
            if used[i]:
                continue
            d = s - a
            if d < -search[0] or d > search[1]:
                continue
            ad = abs(d + search[0] // 2)  # slight forward bias
            if best_d is None or ad < best_d:
                best_d, best_i = ad, i
        if best_i is None:
            out.append(None)
        else:
            used[best_i] = True
            out.append(int(marks_detected[best_i]))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--audio", default="music box synth")
    ap.add_argument("--midi", default="music box synth")
    ap.add_argument("--note", type=int, default=None)
    ap.add_argument("--keys", default=None)
    ap.add_argument("--step", type=int, default=1)
    ap.add_argument("--dur", type=float, default=0.8, help="min note-on hold seconds")
    ap.add_argument("--tail", type=float, default=1.7, help="silence after note-off")
    ap.add_argument("--vel", type=int, default=127)
    ap.add_argument("--wav", default=None)
    ap.add_argument("--baseline", type=float, default=None,
                    help="record N s with NO MIDI and report background level")
    ap.add_argument("--quiet-rms", type=float, default=0.004,
                    help="a 200ms window must be quieter than this before measuring")
    ap.add_argument("--quiet-timeout", type=float, default=45.0,
                    help="max seconds to wait for silence before aborting")
    args = ap.parse_args()

    if args.list:
        import sounddevice as sd
        import mido
        for i, d in enumerate(sd.query_devices()):
            if d["max_input_channels"] > 0 and "music box" in d["name"].lower():
                print("audio in:", i, d["name"], "ch=", d["max_input_channels"],
                      "fs=", d["default_samplerate"],
                      "api=", sd.query_hostapis(d["hostapi"])["name"])
        for i, nm in enumerate(mido.get_output_names()):
            if "music box" in nm.lower():
                print("midi out:", i, nm)
        return

    if args.note is not None:
        notes = [args.note]
    elif args.keys:
        if "-" in args.keys:
            a, b = args.keys.split("-")
            notes = list(range(int(a), int(b) + 1, args.step))
        else:
            notes = [int(v) for v in args.keys.split(",")]
    elif args.baseline is not None:
        notes = []
    else:
        ap.error("need --note or --keys (or --list)")

    dev, dinfo, api = find_audio_input(args.audio)
    if dev is None:
        print("audio input not found", file=sys.stderr); sys.exit(1)
    mport_i, mport_name = find_midi_out(args.midi)
    if mport_i is None:
        print("MIDI output not found", file=sys.stderr); sys.exit(1)
    print(f"audio in: [{dev}] {dinfo['name']!r} ({api})")
    print(f"midi out: [{mport_i}] {mport_name!r}")

    import sounddevice as sd
    import mido

    if args.baseline is not None:
        _buf = []
        _lk = threading.Lock()

        def _cb(indata, frames, t, st_):
            with _lk:
                _buf.append(indata[:, 0].copy())

        st = sd.InputStream(device=dev, samplerate=FS, channels=1,
                            dtype="float32", callback=_cb)
        st.start(); time.sleep(args.baseline); st.stop(); st.close()
        rec = np.concatenate(_buf) if _buf else np.zeros(1, np.float32)
        hop = int(0.1 * FS)
        rs = np.array([np.sqrt(np.mean(rec[i:i + hop] ** 2))
                       for i in range(0, max(1, len(rec) - hop), hop)] or [0.0])
        quiet = float(np.mean(rs < args.quiet_rms))
        # longest contiguous run of quiet 100 ms windows
        run = best = 0
        for v in rs:
            run = run + 1 if v < args.quiet_rms else 0
            best = max(best, run)
        print(f"baseline {args.baseline:.1f}s  rms_all={np.sqrt(np.mean(rec.astype(np.float64)**2)):.4f} "
              f"max100ms={rs.max():.4f} min100ms={rs.min():.4f} "
              f"quiet_frac(<{args.quiet_rms})={quiet:.2f}  longest_quiet={best*0.1:.1f}s")
        return

    # per-note hold: longer for low notes so the window spans enough periods
    plan = []
    for n in notes:
        fexp = note_freq(n)
        dur = min(4.0, max(args.dur, 24.0 / fexp))
        plan.append((n, dur))

    buf = []
    lock = threading.Lock()
    frames_written = [0]

    def cb(indata, frames, t, status):
        with lock:
            buf.append(indata[:, 0].copy())
            frames_written[0] += frames

    out = mido.open_output(mport_name)
    marks = []
    stream = sd.InputStream(device=dev, samplerate=FS, channels=1,
                            dtype="float32", blocksize=0, callback=cb)
    stream.start()
    time.sleep(0.3)

    # Gate: do not measure while the built-in Player is still looping scores —
    # its notes would mix with ours. Wait for a quiet 200 ms window.
    t0 = time.time()
    while True:
        time.sleep(0.2)
        with lock:
            tail = np.concatenate(buf)[-int(0.2 * FS):] if buf else np.ones(1)
        qr = float(np.sqrt(np.mean(tail.astype(np.float64) ** 2)))
        if qr < args.quiet_rms:
            print(f"background quiet (rms={qr:.4f}) - starting")
            break
        if time.time() - t0 > args.quiet_timeout:
            print(f"ABORT: background still playing (rms={qr:.4f} >= {args.quiet_rms}). "
                  f"Long-press KEY3 (PlayerStop) to stop playback, then rerun.",
                  file=sys.stderr)
            stream.stop(); stream.close(); out.close()
            return

    for n, dur in plan:
        with lock:
            marks.append(frames_written[0])
        out.send(mido.Message("sysex", data=[0x7D, 0x4D, 0x42, 0x01]))
        out.send(mido.Message("note_on", note=n, velocity=args.vel, channel=0))
        time.sleep(dur)
        out.send(mido.Message("note_off", note=n, velocity=0, channel=0))
        time.sleep(args.tail)
    time.sleep(0.2)
    stream.stop(); stream.close(); out.close()

    with lock:
        rec = np.concatenate(buf) if buf else np.zeros(0, np.float32)
    if rec.size == 0:
        print("no audio captured", file=sys.stderr); sys.exit(1)
    if args.wav:
        import soundfile as sf
        sf.write(args.wav, rec, FS, subtype="PCM_16")
        print("wrote", args.wav)

    det = detect_markers(rec)
    starts = assign_markers(det, marks)
    print(f"markers detected {len(det)}, assigned {sum(s is not None for s in starts)}/{len(notes)}\n")

    print(f"{'key':>4} {'expectHz':>9} {'measHz':>9} {'cents':>7} {'ac':>9} {'fft':>9} {'rms':>7}")
    errs, keyed = [], []
    Lm = len(MARKER)
    for idx, (n, dur) in enumerate(plan):
        s = starts[idx]
        if s is not None:
            # start strictly AFTER the marker (+guard) so the marker burst never
            # pollutes the analysis window
            seg_start = s + Lm + 8
        else:
            seg_start = marks[idx] + 64
        nxt = starts[idx + 1] if idx + 1 < len(starts) else None
        span = int((dur + args.tail) * FS)
        # end BEFORE the next note's marker (that marker is the next region's
        # start), so this note's window cannot include it either
        seg_end = nxt if nxt is not None else (seg_start + span)
        if seg_end - seg_start > span:
            seg_end = seg_start + span
        seg = rec[seg_start:seg_end]
        fexp = note_freq(n)
        if seg.size < int(0.12 * FS):
            print(f"{n:>4} {fexp:>9.2f}   (too short)"); continue
        win = best_window(seg, FS)
        fexp = note_freq(n)
        f_fft = f0_fft_band(win, FS, fexp * 0.72, fexp * 1.42)
        f_ac = f0_autocorr(win, FS, fexp * 0.88, fexp * 1.14)
        rms = float(np.sqrt(np.mean(np.asarray(win, np.float64) ** 2)))
        # the zero-padded FFT peak is the reliable estimator across the range;
        # autocorr is only cross-checked (it can lock to a subharmonic).
        f = f_fft if f_fft is not None else f_ac
        if f is None:
            print(f"{n:>4} {fexp:>9.2f}   (no f0, rms={rms:.4f})"); continue
        e = cents(f, fexp)
        errs.append(e); keyed.append(n)
        flag = "" if abs(e) < 15 else "  <--"
        print(f"{n:>4} {fexp:>9.2f} {f:>9.3f} {e:>+7.2f} "
              f"{(f_ac or 0):>9.3f} {(f_fft or 0):>9.3f} {rms:>7.4f}{flag}")

    if errs:
        e = np.array(errs)
        k = np.array(keyed)
        # robust fit: drop gross outliers (|e|>15c, e.g. a mis-picked octave) and
        # very low keys where the FFT bin (fs/n) is too coarse to resolve cents.
        df_ok = k >= 24
        good = df_ok & (np.abs(e) < 15)
        if good.sum() >= 3:
            slope, intercept = np.polyfit(k[good], e[good], 1)
        else:
            slope = intercept = float("nan")
        print(f"\nSUMMARY n={len(e)}  mean={e.mean():+.2f}c  std={e.std():.2f}c  "
              f"min={e.min():+.2f}c  max={e.max():+.2f}c")
        if good.sum():
            eg = e[good]
            print(f"  reliable (key>=24, |c|<15): n={good.sum()}  "
                  f"mean={eg.mean():+.2f}c  std={eg.std():.2f}c  "
                  f"min={eg.min():+.2f}c  max={eg.max():+.2f}c")
        print(f"  cents vs key linear fit (reliable): slope={slope:+.4f} c/key  "
              f"intercept={intercept:+.2f}c  (slope~0 => no progressive drift)")


if __name__ == "__main__":
    main()
