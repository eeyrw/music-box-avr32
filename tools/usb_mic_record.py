"""Record from the AVR32 USB microphone and report level.

The AVR32 composite enumerates as a mono 32 kHz USB microphone
("AVR32 WaveTable Synth").  Unlike the PIC32 tools this one does not need a
flash CDC port: it only opens the audio input endpoint.

Usage:
    .venv\\Scripts\\python.exe tools\\usb_mic_record.py [seconds] [out.wav]

Requires numpy and sounddevice in the project venv.
"""
from __future__ import annotations

import sys
import time
import wave

import numpy as np
import sounddevice as sd

NAME = "AVR32"
RATE = 32000


def find_mic() -> tuple[int | None, dict | None]:
    devices = list(sd.query_devices())
    for i, d in enumerate(devices):
        if NAME in d["name"] and d["max_input_channels"] >= 1 and int(d["default_samplerate"]) == RATE:
            return i, d
    for i, d in enumerate(devices):
        if NAME in d["name"] and d["max_input_channels"] >= 1:
            return i, d
    return None, None


def main() -> int:
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
    out_path = sys.argv[2] if len(sys.argv) > 2 else None

    dev, info = find_mic()
    if dev is None:
        print("AVR32 USB microphone not found")
        for i, d in enumerate(sd.query_devices()):
            if d["max_input_channels"] >= 1:
                print(f"  [{i}] {d['name']} in={d['max_input_channels']} sr={int(d['default_samplerate'])}")
        return 1
    rate = int(info["default_samplerate"])
    print(f"device [{dev}] {info['name']!r} rate={rate}")

    chunks: list[np.ndarray] = []

    def cb(indata, frames, t, status):  # noqa: ANN001
        chunks.append(indata.copy())

    try:
        with sd.InputStream(device=dev, channels=1, samplerate=rate,
                            dtype="int16", callback=cb):
            time.sleep(seconds)
    except Exception as exc:  # noqa: BLE001
        print(f"stream error: {type(exc).__name__}: {exc}")
        return 2

    if not chunks:
        print("no audio callbacks received (endpoint is not delivering data)")
        return 3

    x = np.concatenate(chunks)[:, 0].astype(np.float64)
    rms = float(np.sqrt((x * x).mean()))
    peak = int(np.abs(x).max())
    nz = int(np.count_nonzero(x))
    print(f"blocks={len(chunks)} samples={len(x)} rms={rms:.1f} peak={peak} nonzero={nz}")

    if out_path:
        with wave.open(out_path, "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(rate)
            w.writeframes(np.concatenate(chunks).astype("<i2").tobytes())
        print(f"wrote {out_path}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
