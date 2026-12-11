"""Shared helpers for the Music Box USB CDC ports (VID 04D8 / PID 0059).

The firmware exposes two CDC interfaces on the same VID:PID:

* MI_02 (CDC1) -- debug telemetry, speaks no upload commands;
* MI_06 (CDC2) -- the flash shell (`I`, `W`, `X`, `K`, ...).

Only MI_06 speaks the upload protocol.  `find_flash_port()` identifies it by
the USB interface number (Windows location `x.6`, Linux sysfs `:1.6`) and
falls back to probing each candidate with `I` when no interface number is
available (macOS, old drivers).  It never guesses blindly: a wrong port would
otherwise swallow a whole upload in silence.

Works on Windows, Linux and macOS with pyserial.  On Linux the user needs
read/write access to /dev/ttyACM* (usually the `dialout` group).
"""
from __future__ import annotations

import re
import sys
import time
import zlib

import serial
from serial import SerialException
from serial.tools import list_ports

VID = 0x04D8
PID = 0x0059
FLASH_INTERFACE = 6

HANDSHAKE_TIMEOUT = 2.0    # seconds; `I` is answered immediately
COMMAND_TIMEOUT = 10.0     # seconds; S/P/final INFO after the upload
REPLY_TIMEOUT = 300.0      # seconds; erase + program of 2 MB can take a while
WRITE_TIMEOUT = 8.0        # below the firmware's 10 s no-data watchdog
WRITE_CHUNK = 4096


def crc32(data: bytes) -> int:
    """CRC-32/ISO-HDLC; identical to the firmware crc32_byte() loop."""
    return zlib.crc32(data) & 0xFFFFFFFF


def configure_console() -> None:
    """Keep non-ASCII device/file names printable when output is redirected."""
    for stream in (sys.stdout, sys.stderr):
        reconfigure = getattr(stream, "reconfigure", None)
        if reconfigure is None:
            continue
        try:
            reconfigure(errors="replace")
        except (ValueError, OSError):
            pass


def _interface_hint(port) -> "int | None":
    text = " ".join(
        str(x)
        for x in (
            getattr(port, "hwid", ""),
            getattr(port, "description", ""),
            getattr(port, "interface", ""),
        )
        if x
    )
    # Last resort for drivers that leave the raw hardware id untouched.
    m = re.search(r"MI_(\d+)", text, re.I)
    if m:
        return int(m.group(1))
    location = (getattr(port, "location", "") or "").strip()
    # Linux sysfs: "<bus>-<port>:<config>.<interface>", e.g. "1-1:1.6".
    m = re.search(r":(\d+)\.(\d+)$", location)
    if m:
        return int(m.group(2))
    # Windows pyserial: "1-2:x.6" (x = composite interface).
    m = re.search(r"x\.(\d+)$", location)
    if m:
        return int(m.group(1))
    return None


def _is_music_box(port) -> bool:
    if port.vid == VID and port.pid == PID:
        return True
    hwid = (getattr(port, "hwid", "") or "").upper().replace(" ", "")
    return "04D8:0059" in hwid


def _open_raw(device: str, timeout: float) -> serial.Serial:
    ser = serial.Serial(device, 115200, timeout=timeout, write_timeout=timeout)
    try:
        ser.dtr = True
        ser.rts = True
    except (SerialException, OSError, AttributeError):
        pass
    return ser


def _probe_once(device: str) -> bool:
    try:
        ser = _open_raw(device, 1.0)
    except (SerialException, OSError):
        return False
    try:
        time.sleep(0.15)
        ser.reset_input_buffer()
        ser.write(b"I\n")
        deadline = time.time() + 1.0
        while time.time() < deadline:
            line = ser.readline()
            if not line:
                break
            if b"INFO " in line:
                return True
        return False
    except (SerialException, OSError):
        return False
    finally:
        try:
            ser.close()
        except Exception:
            pass


def _probe(device: str, attempts: int = 2) -> bool:
    # Right after boot the SPI-flash probe / bank CRC can delay the INFO line.
    return any(_probe_once(device) for _ in range(attempts))


def find_flash_port(explicit: "str | None" = None) -> str:
    """Return the device path of the MI_06 flash CDC.

    An explicit `--port` is returned unchanged; the upload scripts send a
    short-timeout `I` handshake afterwards to confirm it answers.  Otherwise
    the port is identified by USB interface number, or by probing with `I`.
    """
    if explicit:
        return explicit

    ports = [p for p in list_ports.comports() if _is_music_box(p)]
    if not ports:
        raise RuntimeError(
            "Music Box USB CDC not found (VID:PID=04D8:0059). "
            "Is the device connected? Use --port to pick one explicitly."
        )

    # macOS exposes both /dev/tty.* and /dev/cu.*; only cu.* is safe to open.
    if sys.platform == "darwin":
        ports.sort(key=lambda p: 0 if p.device.startswith("/dev/cu.") else 1)

    hinted = [p for p in ports if _interface_hint(p) == FLASH_INTERFACE]
    if hinted:
        return hinted[0].device

    for port in ports:
        if _probe(port.device):
            return port.device

    raise RuntimeError(
        "could not identify the flash CDC (MI_06) among: "
        + ", ".join(p.device for p in ports)
        + ". Use --port (MI_06 is the second CDC interface)."
    )


def open_flash_port(device: str, baud: int = 115200,
                    read_timeout: float = HANDSHAKE_TIMEOUT) -> serial.Serial:
    """Open the flash CDC with a short handshake timeout by default."""
    ser = serial.Serial(device, baud, timeout=read_timeout,
                        write_timeout=WRITE_TIMEOUT)
    try:
        ser.dtr = True
        ser.rts = True
    except (SerialException, OSError, AttributeError):
        pass
    time.sleep(0.2)
    ser.reset_input_buffer()
    return ser


def read_line(ser: serial.Serial, timeout: "float | None" = None) -> str:
    """Read one reply line, optionally overriding the port timeout."""
    old = ser.timeout
    if timeout is not None:
        ser.timeout = timeout
    try:
        line = ser.readline()
    finally:
        try:
            ser.timeout = old
        except (SerialException, OSError):
            pass
    if not line:
        raise TimeoutError("timed out waiting for a reply line")
    if not line.endswith(b"\n"):
        raise TimeoutError(f"truncated reply: {line!r}")
    return line.decode("ascii", "replace").strip()


def handshake(ser: serial.Serial, attempts: int = 2) -> str:
    """Send `I` and return the INFO line; fails fast on a non-flash port.

    The debug CDC is chatty, so a wrong `--port` answers with telemetry
    instead of INFO -- return that line and let the caller report it.  The
    debug CDC also never drains its OUT endpoint, so the write itself can
    block; use the short handshake timeout for writes too.
    """
    old_write = ser.write_timeout
    ser.write_timeout = HANDSHAKE_TIMEOUT
    last = None
    try:
        for attempt in range(attempts):
            if attempt:
                # Terminate a partial command left in the shell by an aborted
                # previous session, then drain its ERR reply.
                try:
                    ser.write(b"\n")
                except serial.SerialTimeoutException:
                    break
                time.sleep(0.1)
                ser.reset_input_buffer()
            try:
                ser.write(b"I\n")
            except serial.SerialTimeoutException:
                raise TimeoutError(
                    "handshake write timed out (wrong --port? "
                    "MI_06 is the flash CDC, MI_02 is debug telemetry)"
                )
            try:
                line = read_line(ser, HANDSHAKE_TIMEOUT)
            except TimeoutError:
                if attempt + 1 == attempts:
                    raise
                continue
            if line.startswith("INFO "):
                return line
            last = line
        if last is not None:
            return last
    finally:
        try:
            ser.write_timeout = old_write
        except (SerialException, OSError):
            pass
    raise TimeoutError(
        "no INFO handshake (MI_06 is the flash CDC, MI_02 is debug telemetry)"
    )


def write_payload(ser: serial.Serial, data: bytes, chunk: int = WRITE_CHUNK) -> None:
    """Stream the payload in chunks, with progress on a terminal.

    Chunking gives Ctrl-C a chance to interrupt a 2 MB upload and lets an
    `ERR ...` emitted by the firmware abort the write instead of desyncing
    the shell (leftover payload bytes would be parsed as commands).
    """
    total = len(data)
    progress = sys.stderr.isatty() and total >= 16384
    next_mark = 10
    written = 0
    for offset in range(0, total, chunk):
        # Check only *between* chunks: after the last byte the device may
        # already be sending OK, and consuming it here would lose the reply.
        # The firmware sends nothing between `R` and the final OK/ERR, so any
        # pending byte means the transfer went wrong -- abort on all of it.
        if offset and ser.in_waiting:
            pending = ser.read(ser.in_waiting)
            raise RuntimeError(
                "device sent data during the transfer: "
                + pending.decode("ascii", "replace").strip()
            )
        piece = data[offset:offset + chunk]
        try:
            ser.write(piece)
        except serial.SerialTimeoutException:
            raise RuntimeError(
                "write timed out; the device stopped consuming data"
            )
        written += len(piece)
        if progress:
            percent = written * 100 // total
            if percent >= next_mark:
                print(f"\r  {percent:3d}%", end="", file=sys.stderr, flush=True)
                next_mark = (percent // 10 + 1) * 10
    if progress:
        print(file=sys.stderr)


def close_quietly(ser: serial.Serial) -> None:
    """Close without raising: a bank upload reboots the device mid-close."""
    try:
        ser.close()
    except Exception:
        pass
