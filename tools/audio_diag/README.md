# Audio diagnostic tools

Purpose: reproduce and locate digital clicks ("刺啦") in the synth/recording path.

## Firmware side

The firmware accepts a short SysEx marker:

```
F0 7D 4D 42 01 F7   start
F0 7D 4D 42 02 F7   end
```

On receipt, the audio worker injects a 32-sample known pattern into the USB
recording stream only. It is not sent to I2S/speaker and is not audible.

## Setup

```powershell
powershell -ExecutionPolicy Bypass -File tools/audio_diag/setup_venv.ps1
```

The venv is `.venv` in the project root, created with `D:\Python310\python.exe`.

## Run

Default mode stops the on-board score first (over the flash CDC port). Use
`--score` to record continuous on-board SSPL playback instead.

```powershell
.\.venv\Scripts\python.exe tools\audio_diag\diag.py --serial COM19
.\.venv\Scripts\python.exe tools\audio_diag\diag.py --score --max-seconds 20 --serial COM19

# actual MIDI file, first 10 seconds; NoteOn + NoteOff + velocity are sent
.\.venv\Scripts\python.exe tools\audio_diag\diag.py `
  --midi-file "C:\Users\yuan\Desktop\midi合集\Flight_of_the_Bumblebee.mid" `
  --max-seconds 10 --midi-port 1 --audio-device 34 --serial COM19

# after a NoteOff release test, record a long tail
.\.venv\Scripts\python.exe tools\audio_diag\diag.py `
  --midi-file tools\audio_diag\test_midi\note_hold_test.mid `
  --tail 8 --midi-port 1 --audio-device 34 --serial COM19
```

Optional discovery args:

```powershell
# list MIDI outputs and audio inputs
.\.venv\Scripts\python.exe tools\audio_diag\diag.py --list

# force devices
.\.venv\Scripts\python.exe tools\audio_diag\diag.py --midi-port "Music Box Synth" --audio-device 38 --serial COM19
```

The tool:
1. Sends `S` to the flash CDC port to stop the score.
2. Starts a 32 kHz USB microphone recording.
3. Sends the SysEx start marker.
4. Plays a fixed MIDI note pattern, or a MIDI file with NoteOn/NoteOff.
5. Sends the SysEx end marker.
6. Finds both markers in the recording, aligns time to the start marker, and
   writes WAV, CSV, JSON and PNG diagnostic plots under `tools/audio_diag/out/`.
   `*_spec.png` is the spectrogram with broadband vertical lines marked; red
   lines are classified as inter-note, cyan as note-onset.

The analysis reports peaks/clipping, sample-to-sample outliers, robust
high-pass residuals, marker offsets, and outlier phase modulo 8/64/256 samples.
The marker windows are excluded from outlier counts.

Patterns:

```text
arp      three high-register arpeggios (default)
single   one note (60) then silence
tail     four high notes then silence
sparse   five high notes with gaps
silence  markers only, no notes
```

`--pattern tail` is the envelope/tail test. Use high notes for fixed-duration
tail analysis: low notes have a multi-second `WAVETABLE_ATTACK_LEN` and are
still in their normal sample attack when a 2.3 s tail window starts.

## Additional research tools

`diag.py` writes `<base>_spec.png` (spectrogram) and `<base>_spec.csv` (one row
per broadband vertical line, with `flat_raw`, `flat_res`, centroid and band
energies). Further offline analysis:

```powershell
# spectral features + optional HPSS/IsolationForest anomaly audit
.\.venv\Scripts\python.exe tools\audio_diag\analyze.py `
  --base tools/audio_diag/out/diag_20261204_205355 --librosa

# inspect the piano sample's loop seam (values/derivatives)
.\.venv\Scripts\python.exe tools\audio_diag\wavetable_loop.py

# compressor dB/gain table numeric audit
.\.venv\Scripts\python.exe tools\audio_diag\compressor_audit.py
.\.venv\Scripts\python.exe tools\audio_diag\table_audit.py

# deterministic attack vs voice-steal A/B
.\.venv\Scripts\python.exe tools\audio_diag\diag.py `
  --midi-file tools\audio_diag\test_midi\t2_steal_full_level.mid `
  --max-seconds 6 --midi-port 1 --audio-device 34 --serial COM19

# continuous exact-zero runs
.\.venv\Scripts\python.exe tools\audio_diag\zero_runs.py --base tools\audio_diag\out\diag_...
.\.venv\Scripts\python.exe tools\audio_diag\zero_runs.py --all
```

Interpretation: a real full-band click has high raw spectral flatness and
energy in every band in a very short frame. Harmonic note attacks can still
make a bright vertical line; compare `flat_raw`/`flat_res`, centroid, and the
8–16 kHz band before calling it a click. Note-on latency on Windows USB-MIDI
was measured around 40–50 ms, which is why the onset window is 65 ms.
