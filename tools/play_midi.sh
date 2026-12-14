#!/usr/bin/env bash
# Play a Standard MIDI File to the AVR32 USB-MIDI port and always panic
# (stop + all notes off) when the player exits or is interrupted.
#
# The panic goes over CDC, not raw MIDI, so it still works when aplaymidi / a
# DAW is holding the MIDI port open or leaves notes stuck.
set -euo pipefail

if [ $# -lt 1 ]; then
    echo "usage: $0 <file.mid>" >&2
    exit 2
fi

ROOT=$(cd "$(dirname "$0")/.." && pwd)
PY="$ROOT/.venv-linux/bin/python"
[ -x "$PY" ] || PY=python3

PORT=$(aplaymidi -l | awk '/AVR32 WaveTable Synth/{print $1; exit}')
if [ -z "${PORT:-}" ]; then
    echo "AVR32 WaveTable Synth MIDI port not found" >&2
    aplaymidi -l >&2 || true
    exit 1
fi

child=""
cleanup() {
    if [ -n "$child" ]; then
        kill -INT "$child" 2>/dev/null || true
        wait "$child" 2>/dev/null || true
    fi
    "$PY" "$ROOT/tools/panic.py" >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM

echo "MIDI: $PORT (panic via CDC on exit/interrupt)"
aplaymidi -p "$PORT" "$1" &
child=$!
wait "$child"
