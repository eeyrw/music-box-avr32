"""Read the board's debug USART from the CH340 serial adapter.

Usage:
    python tools/serial_mon.py            # list ports and pick the first non-CDC
    python tools/serial_mon.py COM7 57600
"""
import sys
import time

import serial
from serial.tools import list_ports


def pick_port():
    ports = list(list_ports.comports())
    if not ports:
        print("no serial ports found")
        return None
    print("serial ports:")
    for p in ports:
        print("  %s  %s  (%s)" % (p.device, p.description, p.hwid))
    return ports[0].device


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else pick_port()
    if not port:
        return 1
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 57600
    print("opening %s @ %d 8N1" % (port, baud))
    with serial.Serial(port, baud, timeout=1) as ser:
        start = time.time()
        while True:
            line = ser.readline()
            if line:
                try:
                    text = line.decode("ascii", "replace").rstrip()
                except Exception:
                    text = repr(line)
                print("%8.3f %s" % (time.time() - start, text))
                sys.stdout.flush()


if __name__ == "__main__":
    sys.exit(main())
