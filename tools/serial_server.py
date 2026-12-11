"""Resident serial server: read COM20 continuously, log lines, broadcast on TCP.

- Log:    tools/serial.log (timestamped text, flushed every line)
- TCP:    127.0.0.1:5555 (raw bytes, for live viewing)
- Reconnects automatically if the port disappears or is busy.
"""
import os
import socket
import sys
import threading
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM20"
BAUD = int(sys.argv[2]) if len(sys.argv) > 2 else 57600
LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "serial.log")
TCP_PORT = int(sys.argv[3]) if len(sys.argv) > 3 else 5555

_clients = []
_lock = threading.Lock()


def tcp_server():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", TCP_PORT))
    srv.listen(8)
    while True:
        try:
            conn, _ = srv.accept()
            with _lock:
                _clients.append(conn)
        except Exception:
            time.sleep(0.5)


def broadcast(data):
    with _lock:
        for conn in list(_clients):
            try:
                conn.sendall(data)
            except Exception:
                try:
                    conn.close()
                except Exception:
                    pass
                _clients.remove(conn)


def main():
    threading.Thread(target=tcp_server, daemon=True).start()
    log = open(LOG, "ab", buffering=0)
    log.write(("--- server start %s %s@%d ---\n" %
               (time.strftime("%Y-%m-%d %H:%M:%S"), PORT, BAUD)).encode())
    buf = b""
    while True:
        try:
            ser = serial.Serial(PORT, BAUD, timeout=0.5)
        except Exception:
            time.sleep(1.0)
            continue
        try:
            while True:
                try:
                    data = ser.read(256)
                except Exception:
                    break
                if not data:
                    continue
                broadcast(data)
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    text = line.decode("ascii", "replace").rstrip("\r")
                    log.write(("%s %s\n" % (time.strftime("%H:%M:%S"), text)).encode())
        finally:
            try:
                ser.close()
            except Exception:
                pass
            time.sleep(0.5)


if __name__ == "__main__":
    try:
        main()
    except Exception:
        import traceback
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "serial_err.log"), "a") as f:
            f.write(traceback.format_exc())
