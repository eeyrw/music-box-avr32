"""Stream a serial port to stdout for N seconds (pyserial)."""
import sys
import time

import serial

port = sys.argv[1] if len(sys.argv) > 1 else "COM20"
baud = int(sys.argv[2]) if len(sys.argv) > 2 else 57600
seconds = float(sys.argv[3]) if len(sys.argv) > 3 else 30.0

ser = serial.Serial(port, baud, timeout=0.2)
end = time.time() + seconds
try:
    while time.time() < end:
        chunk = ser.read(256)
        if chunk:
            sys.stdout.write(chunk.decode("ascii", "replace"))
            sys.stdout.flush()
finally:
    ser.close()
