#!/usr/bin/env python3
"""Emergency panic over the CDC download port.

Stops the internal score and hard-silences every synth voice.  This is the
reliable fallback when the MIDI port is held open by an interrupted player
(aplaymidi/DAW): the CDC interface is separate from USB-MIDI.

Usage:
    .venv-linux/bin/python tools/panic.py
    .venv-linux/bin/python tools/panic.py --port /dev/ttyACM1
"""
from __future__ import annotations

import argparse
import sys

from mb_serial import (
    COMMAND_TIMEOUT,
    close_quietly,
    configure_console,
    find_flash_port,
    handshake,
    open_flash_port,
    read_line,
)


def main(argv=None) -> int:
    configure_console()
    ap = argparse.ArgumentParser(description="Stop playback and silence all voices.")
    ap.add_argument("--port", help="CDC device (default: auto-detect 03EB:2423)")
    args = ap.parse_args(argv)

    try:
        device = find_flash_port(args.port)
    except RuntimeError as exc:
        sys.exit(str(exc))

    try:
        ser = open_flash_port(device, 115200)
    except (OSError, ValueError) as exc:
        sys.exit(f"cannot open {device}: {exc}")

    try:
        info = handshake(ser)
        if not info.startswith("INFO "):
            sys.exit(f"{device} is not the flash shell (got {info!r})")
        ser.write(b"A\n")
        ser.flush()
        reply = read_line(ser, COMMAND_TIMEOUT)
        print(f"{device}: {reply}")
        return 0 if reply == "OK" else 1
    except (TimeoutError, OSError) as exc:
        sys.exit(f"panic failed on {device}: {exc}")
    finally:
        close_quietly(ser)


if __name__ == "__main__":
    sys.exit(main())
