"""Upload an SSPL file to the music-box SPI flash over the CDC download port.

Protocol (see flash_task.c): `I` -> INFO, `W <addr> <len> <crc32>` -> `R`,
stream the bytes -> `OK`, then `P` (or `S` with --no-play) and a final `I`.
This is the cross-platform Python replacement for tools/upload_sspl.ps1.

Usage (run with the project venv so pyserial is available):

    .venv\\Scripts\\python.exe tools\\upload_sspl.py data\\playlist_v3_off.sspl
    python tools/upload_sspl.py data/playlist_v3_off.sspl --port /dev/ttyACM1
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

from mb_serial import (
    COMMAND_TIMEOUT,
    REPLY_TIMEOUT,
    close_quietly,
    configure_console,
    crc32,
    find_flash_port,
    handshake,
    open_flash_port,
    read_line,
    write_payload,
)


def _u32(text: str) -> int:
    try:
        value = int(text, 16) if text.lower().startswith("0x") else int(text, 10)
    except ValueError:
        raise argparse.ArgumentTypeError(f"not an integer: {text!r}")
    if not 0 <= value <= 0xFFFFFFFF:
        raise argparse.ArgumentTypeError(f"out of 32-bit range: {value}")
    return value


def _session(ser, data: bytes, crc: int, args, device: str) -> int:
    info = handshake(ser)
    print(f"Info: {info}")
    if not info.startswith("INFO "):
        sys.exit(
            f"{device} is not the flash shell (got {info!r}); "
            "the CDC data interface is the download port; debug is on the physical UART"
        )

    size = re.search(r"size=(\d+)", info)
    if not size:
        print("warning: no size= in INFO; skipping the range pre-flight",
              file=sys.stderr)
    elif int(size.group(1)) == 0:
        sys.exit("SPI flash not detected on the device (INFO size=0)")
    elif args.address + len(data) > int(size.group(1)):
        sys.exit(
            f"file is {len(data)} bytes at offset {args.address:#x}; "
            f"the flash is only {int(size.group(1))} bytes"
        )

    ser.write(f"W {args.address} {len(data)} {crc}\n".encode("ascii"))
    ready = read_line(ser, REPLY_TIMEOUT)
    print(f"Device: {ready}")
    if ready != "R":
        sys.exit(f"expected R, got {ready!r}")

    write_payload(ser, data)

    result = read_line(ser, REPLY_TIMEOUT)
    print(f"Device: {result}")
    if result != "OK":
        sys.exit(f"upload failed: {result}")

    # do_write() already restarted playback from score 0; `S` undoes that
    # when the caller asked for a silent upload, `P` keeps the PS parity.
    ser.write(b"S\n" if args.no_play else b"P\n")
    try:
        reply = read_line(ser, COMMAND_TIMEOUT)
    except (TimeoutError, OSError):
        print("warning: upload succeeded but the playback command got no reply",
              file=sys.stderr)
        return 0
    print(f"Device: {reply}")
    if reply != "OK":
        sys.exit(f"playback command failed: {reply}")

    ser.write(b"I\n")
    try:
        after = read_line(ser, COMMAND_TIMEOUT)
    except (TimeoutError, OSError):
        print("warning: upload succeeded but the final INFO probe timed out",
              file=sys.stderr)
        return 0
    print(f"Info after: {after}")
    if not after.startswith("INFO "):
        sys.exit(f"unexpected reply after upload: {after!r}")

    count = re.search(r"count=(\d+)", after)
    if count and int(count.group(1)) == 0:
        sys.exit("upload reported OK but the device still sees 0 scores")

    print("Upload complete.")
    return 0


def main(argv=None) -> int:
    configure_console()
    ap = argparse.ArgumentParser(
        description="Upload an SSPL file to the SPI flash (CDC download port)."
    )
    ap.add_argument("file", type=Path, help="SSPL file to upload")
    ap.add_argument("--address", type=_u32, default=0,
                    help="flash offset (default 0; must match the firmware's "
                         "SSPL_FLASH_OFFSET; accepts 0x...)")
    ap.add_argument("--port", help="serial device (default: auto-detect the CDC port)")
    ap.add_argument("--baud", type=int, default=115200,
                    help="ignored by the USB CDC firmware")
    ap.add_argument("--no-play", action="store_true",
                    help="stop playback after the upload instead of restarting it")
    args = ap.parse_args(argv)

    try:
        data = args.file.read_bytes()
    except OSError as exc:
        sys.exit(f"cannot read {args.file}: {exc}")
    if not data:
        sys.exit("SSPL file is empty")

    crc = crc32(data)
    try:
        device = find_flash_port(args.port)
    except RuntimeError as exc:
        sys.exit(str(exc))

    print(f"Port: {device}")
    print(f"File: {args.file} ({len(data)} bytes, crc32=0x{crc:08X}) "
          f"-> offset 0x{args.address:08X}")

    try:
        ser = open_flash_port(device, args.baud)
    except (OSError, ValueError) as exc:
        sys.exit(f"cannot open {device}: {exc}")

    try:
        return _session(ser, data, crc, args, device)
    except RuntimeError as exc:
        sys.exit(str(exc))
    except TimeoutError as exc:
        sys.exit(f"no reply on {device}: {exc}")
    except OSError as exc:
        sys.exit(f"serial error on {device}: {exc}")
    except KeyboardInterrupt:
        sys.exit("\ninterrupted (wait ~10 s before retrying)")
    finally:
        close_quietly(ser)


if __name__ == "__main__":
    sys.exit(main())
