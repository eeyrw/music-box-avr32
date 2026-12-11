"""Render a preset with FluidSynth (via libfluidsynth) as a reference and measure
pitch per note. Forces: reverb off, chorus off, LINEAR interpolation (method 1).

Uses ctypes against libfluidsynth-3.dll from the fluidsynth win64 build, so the
exact PCM path is FluidSynth's own (not our MCU simulator).

Example:
  python tools/fluidsynth_render.py --sf2 soundfont/TimGM6mb.sf2 \
      --program 8 --keys 24-71 --out out.wav
"""
import argparse
import ctypes as C
import os
import sys

import numpy as np

FS = 32000
DLL_DIR = r"D:\fluidsynth-v2.6.3-win10-x64-cpp11\bin"


def note_freq(n):
    return 440.0 * 2.0 ** ((n - 69) / 12.0)


def cents(f, ref):
    return 1200.0 * np.log2(f / ref) if f > 0 else float("nan")


def f0_fft_band(x, fs, lo_hz, hi_hz):
    x = np.asarray(x, np.float64); x = x - x.mean()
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
    a, b, c = X[k - 1], X[k], X[k + 1]
    d = a - 2 * b + c
    delta = 0.5 * (a - c) / d if d != 0 else 0.0
    return (k + delta) * df


class FluidSynth:
    def __init__(self, sf2, fs, reverb=0, chorus=0, interp=1):
        if hasattr(os, "add_dll_directory"):
            os.add_dll_directory(DLL_DIR)
        self.lib = C.CDLL(os.path.join(DLL_DIR, "libfluidsynth-3.dll"))
        L = self.lib
        L.new_fluid_settings.restype = C.c_void_p
        L.new_fluid_synth.restype = C.c_void_p
        L.new_fluid_synth.argtypes = [C.c_void_p]
        L.delete_fluid_synth.argtypes = [C.c_void_p]
        L.delete_fluid_settings.argtypes = [C.c_void_p]
        L.fluid_settings_setint.argtypes = [C.c_void_p, C.c_char_p, C.c_int]
        L.fluid_settings_setnum.argtypes = [C.c_void_p, C.c_char_p, C.c_double]
        L.fluid_synth_sfload.argtypes = [C.c_void_p, C.c_char_p, C.c_int]
        L.fluid_synth_set_interp_method.argtypes = [C.c_void_p, C.c_int, C.c_int]
        L.fluid_synth_program_change.argtypes = [C.c_void_p, C.c_int, C.c_int]
        L.fluid_synth_noteon.argtypes = [C.c_void_p, C.c_int, C.c_int, C.c_int]
        L.fluid_synth_noteoff.argtypes = [C.c_void_p, C.c_int, C.c_int]
        L.fluid_synth_system_reset.argtypes = [C.c_void_p]
        L.fluid_synth_all_sounds_off.argtypes = [C.c_void_p, C.c_int]
        L.fluid_synth_write_s16.argtypes = [
            C.c_void_p, C.c_int, C.c_void_p, C.c_int, C.c_int,
            C.c_void_p, C.c_int, C.c_int]

        self.settings = L.new_fluid_settings()
        L.fluid_settings_setint(self.settings, b"synth.reverb.active", reverb)
        L.fluid_settings_setint(self.settings, b"synth.chorus.active", chorus)
        L.fluid_settings_setnum(self.settings, b"synth.sample-rate", float(fs))
        self.synth = L.new_fluid_synth(self.settings)
        sid = L.fluid_synth_sfload(self.synth, sf2.encode(), 1)
        if sid < 0:
            raise RuntimeError("sfload failed: %r" % sf2)
        L.fluid_synth_set_interp_method(self.synth, -1, interp)
        self.fs = fs

    def program(self, chan, prog):
        self.lib.fluid_synth_program_change(self.synth, chan, prog)

    def noteon(self, chan, key, vel=127):
        self.lib.fluid_synth_noteon(self.synth, chan, key, vel)

    def noteoff(self, chan, key):
        self.lib.fluid_synth_noteoff(self.synth, chan, key)

    def reset(self):
        self.lib.fluid_synth_system_reset(self.synth)

    def all_sounds_off(self, chan):
        self.lib.fluid_synth_all_sounds_off(self.synth, chan)

    def render(self, frames):
        Lb = (C.c_int16 * frames)()
        Rb = (C.c_int16 * frames)()
        self.lib.fluid_synth_write_s16(self.synth, frames, Lb, 0, 1, Rb, 0, 1)
        return np.frombuffer(Lb, np.int16).copy()

    def close(self):
        self.lib.delete_fluid_synth(self.synth)
        self.lib.delete_fluid_settings(self.settings)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sf2", default=r"C:\Users\yuan\Desktop\WaveTableUtils\soundfont\TimGM6mb.sf2")
    ap.add_argument("--program", type=int, default=8)
    ap.add_argument("--chan", type=int, default=0)
    ap.add_argument("--keys", default="24-71")
    ap.add_argument("--step", type=int, default=1)
    ap.add_argument("--fs", type=int, default=FS)
    ap.add_argument("--dur", type=float, default=0.8)
    ap.add_argument("--gap", type=float, default=1.6)
    ap.add_argument("--wav", default=None)
    args = ap.parse_args()

    if "-" in args.keys:
        a, b = args.keys.split("-")
        notes = list(range(int(a), int(b) + 1, args.step))
    else:
        notes = [int(v) for v in args.keys.split(",")]

    fs = args.fs
    synth = FluidSynth(args.sf2, fs)
    synth.program(args.chan, args.program)

    dur_n = int(args.dur * fs)
    gap_n = int(args.gap * fs)
    flush_n = int(0.05 * fs)
    out = []
    onsets = []
    pos = 0
    for n in notes:
        onsets.append(pos)
        synth.noteon(args.chan, n, 127)
        out.append(synth.render(dur_n)); pos += dur_n
        synth.noteoff(args.chan, n)
        out.append(synth.render(gap_n)); pos += gap_n
        synth.all_sounds_off(args.chan)      # kill tail, keep program (no bleed)
        out.append(synth.render(flush_n)); pos += flush_n
    synth.close()

    rec = np.concatenate(out).astype(np.int16)
    if args.wav:
        import wave
        with wave.open(args.wav, "wb") as w:
            w.setnchannels(1); w.setsampwidth(2); w.setframerate(fs)
            w.writeframes(rec.tobytes())
        print("wrote", args.wav)

    print(f"{'key':>4} {'expectHz':>9} {'measHz':>9} {'cents':>7}")
    errs, keyed = [], []
    for i, n in enumerate(notes):
        start = onsets[i] + int(0.02 * fs)
        seg = rec[start:start + dur_n].astype(np.float64)
        fexp = note_freq(n)
        f = f0_fft_band(seg, fs, fexp * 0.72, fexp * 1.42)
        if f is None:
            print(f"{n:>4} {fexp:>9.2f}   (no f0)"); continue
        e = cents(f, fexp)
        errs.append(e); keyed.append(n)
        print(f"{n:>4} {fexp:>9.2f} {f:>9.3f} {e:>+7.2f}")

    if errs:
        e = np.array(errs); k = np.array(keyed)
        good = (k >= 24) & (np.abs(e) < 15)
        slope = (np.polyfit(k[good], e[good], 1)[0] if good.sum() >= 3 else float("nan"))
        eg = e[good] if good.sum() else e
        print(f"\nSUMMARY n={len(e)} reliable={good.sum()} mean={eg.mean():+.2f}c "
              f"std={eg.std():.2f}c min={eg.min():+.2f} max={eg.max():+.2f} slope={slope:+.4f}c/key")


if __name__ == "__main__":
    main()
