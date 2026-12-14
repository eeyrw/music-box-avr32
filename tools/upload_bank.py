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
import struct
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

BANK_BODY_MAX = 0x67C00  # 424960, matches BANK_FLASH_MAX_IMAGE in BankFlash.h
EXPECTED_RATE = 32000


def validate_bank(data: bytes) -> str:
    """Reject a non-v8 / wrong-rate / out-of-bounds image on the host.

    The firmware also validates the image, but doing it before the erase means
    a bad bank never destroys the currently working internal-flash bank.
    """
    if len(data) < 20:
        raise ValueError("file is shorter than a v8 header")
    magic, version, hsize, zones, presets, instr, rate, _flags = \
        struct.unpack_from(">4sHHHHHIH", data, 0)
    if magic != b"WTB1" or version != 8 or hsize != 20:
        raise ValueError(
            f"not a v8 WTB1 bank (magic={magic!r} version={version} header={hsize})"
        )
    if rate != EXPECTED_RATE:
        raise ValueError(f"bank output_rate={rate} Hz, expected {EXPECTED_RATE}")

    p_off = 20
    i_off = p_off + presets * 8
    z_off = i_off + instr * 8
    pcm_off = z_off + zones * 36
    if pcm_off > len(data):
        raise ValueError(
            f"tables end at {pcm_off} but file is {len(data)} bytes"
        )

    for i in range(presets):
        _b, _p, _kl, _kh, first, count = struct.unpack_from(">BBBBHH", data, p_off + i * 8)
        if first + count > instr:
            raise ValueError(f"preset {i}: instruments {first}+{count} > {instr}")
    for i in range(instr):
        first, count, _kl, _kh, _rsv = struct.unpack_from(">HHBBH", data, i_off + i * 8)
        if first + count > zones:
            raise ValueError(f"instrument {i}: zones {first}+{count} > {zones}")
    for i in range(zones):
        v = struct.unpack_from(">IIHHHHHHHHHHBBBBBBbb", data, z_off + i * 36)
        soff, _pscale, slen, llen = v[0], v[1], v[2], v[3]
        flags = v[17]
        if slen == 0 or llen > slen or _pscale == 0:
            raise ValueError(f"zone {i}: invalid length/loop/pitch_scale")
        width = 1 if (flags & 4) else 2
        need = slen + (2 if llen else 1)
        if soff > len(data) - pcm_off:
            raise ValueError(f"zone {i}: sample_offset {soff} out of range")
        if need > (len(data) - pcm_off - soff) // width:
            raise ValueError(f"zone {i}: PCM {need * width} B exceeds file")
    return f"v8 mcu32k, {zones} zones, {presets} presets, {instr} instruments, {rate} Hz"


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
    ap.add_argument("file", type=Path, help=f"bank body file (max {BANK_BODY_MAX} bytes)")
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

    try:
        summary = validate_bank(data)
    except ValueError as exc:
        sys.exit(f"invalid bank: {exc}")
    print(f"Bank: {summary}")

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
