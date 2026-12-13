"""Upload a WaveTableBank.bin into the AVR32 internal program flash (bank region).

The device erases its reserved bank region, streams the file, verifies the
CRC, writes the metadata and reloads into the new bank.  This is the
cross-platform Python replacement for tools/upload_bank.ps1.

Usage (run with the project venv so pyserial is available):

    .venv\\Scripts\\python.exe tools\\upload_bank.py WaveTableBank.bin
    python tools/upload_bank.py WaveTableBank.bin --port /dev/ttyACM1
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

from mb_serial import (
    COMMAND_TIMEOUT,
    close_quietly,
    configure_console,
    crc32,
    find_flash_port,
    handshake,
    open_flash_port,
    read_line,
    write_payload,
)

BANK_BODY_MAX = 0x67A00  # 424448, matches BANK_FLASH_MAX_IMAGE in BankFlash.h


def _session(ser, data: bytes, crc: int, device: str) -> int:
    info = handshake(ser)
    print(f"Info: {info}")
    if not info.startswith("INFO "):
        sys.exit(
            f"{device} is not the flash shell (got {info!r}); "
            "the CDC data interface is the download port; debug is on the physical UART"
        )

    ser.write(f"X {len(data)} {crc}\n".encode("ascii"))
    ready = read_line(ser, COMMAND_TIMEOUT)
    print(f"Device: {ready}")
    if ready != "R":
        if ready.startswith("ERR busy"):
            sys.exit("device busy: stop playback and retry")
        sys.exit(f"expected R, got {ready!r}")

    write_payload(ser, data)

    started = time.time()
    try:
        result = read_line(ser, COMMAND_TIMEOUT)
    except (TimeoutError, OSError) as exc:
        # The firmware writes the metadata, sends OK, waits 30 ms and resets.
        # A quick EOF/EOF-like error therefore means the transfer ended; a
        # full timeout with the port still open means the device is stuck.
        if not isinstance(exc, TimeoutError) or time.time() - started < 2.0:
            print("warning: no OK before the transfer ended; "
                  "the write most likely succeeded.")
            print("verify with 'K' after reconnecting.")
            return 0
        sys.exit("no OK and the device is still connected; upload unconfirmed")

    print(f"Device: {result}")
    if result.startswith("ERR"):
        sys.exit(f"upload failed: {result}")
    if not result.startswith("OK"):
        sys.exit(f"unexpected reply: {result!r}")

    print("Upload complete; the device reloads and uses the new bank.")
    return 0


def main(argv=None) -> int:
    configure_console()
    ap = argparse.ArgumentParser(
        description="Upload a WaveTableBank.bin into the internal bank flash."
    )
    ap.add_argument("file", type=Path, help="bank body file (max 60928 bytes)")
    ap.add_argument("--port", help="serial device (default: auto-detect the CDC port)")
    ap.add_argument("--baud", type=int, default=115200,
                    help="ignored by the USB CDC firmware")
    args = ap.parse_args(argv)

    try:
        data = args.file.read_bytes()
    except OSError as exc:
        sys.exit(f"cannot read {args.file}: {exc}")
    if not data:
        sys.exit("bank file is empty")
    if len(data) > BANK_BODY_MAX:
        sys.exit(
            f"bank is {len(data)} bytes; the internal-flash region holds at most "
            f"{BANK_BODY_MAX}"
        )

    crc = crc32(data)
    try:
        device = find_flash_port(args.port)
    except RuntimeError as exc:
        sys.exit(str(exc))

    print(f"Port: {device}")
    print(f"File: {args.file} ({len(data)} bytes, crc32=0x{crc:08X})")

    try:
        ser = open_flash_port(device, args.baud)
    except (OSError, ValueError) as exc:
        sys.exit(f"cannot open {device}: {exc}")

    try:
        return _session(ser, data, crc, device)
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
