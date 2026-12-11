"""Configure JTAG physical + clock, then try SAB reads and halt/step."""
import logging
import sys
import time

from pyedbglib.hidtransport.hidtransportfactory import hid_transport
from pyedbglib.protocols.housekeepingprotocol import Jtagice3HousekeepingProtocol
from pyedbglib.protocols.avr32protocol import Avr32Protocol

logging.basicConfig(level=logging.CRITICAL)
PHYS = 0x80
PHYS_INTERFACE = 0x00
PHYS_JTAG_CLOCK = 0x01


def attempt(label, fn):
    try:
        result = fn()
        print("%-34s OK  %r" % (label, result))
        return True, result
    except Exception as exc:
        print("%-34s ERR %r" % (label, exc))
        return False, None


def main():
    transport = hid_transport()
    transport.connect()
    housekeeper = Jtagice3HousekeepingProtocol(transport)
    housekeeper.start_session()
    avr32 = None
    try:
        avr32 = Avr32Protocol(transport)
        attempt("query commands", lambda: bytes(avr32.query(0x00)).hex())
        attempt("query read memtypes", lambda: bytes(avr32.query(0x06)).hex())
        attempt("query write memtypes", lambda: bytes(avr32.query(0x07)).hex())
        attempt("set physical=JTAG", lambda: avr32.set_byte(PHYS, PHYS_INTERFACE, 0x04))
        attempt("set jtag clock=1000kHz", lambda: avr32.set_le16(PHYS, PHYS_JTAG_CLOCK, 1000))
        attempt("activate(reset=False)",
                lambda: bytes(avr32.activate_physical(False)).hex())

        def sab_read(addr, n=4):
            return bytes(avr32.memory_read(avr32.AVR32_MEMTYPE_SAB, addr, n)).hex()

        for addr in (0x80000000, 0x80000004, 0x80000100, 0x00000000, 0x00000004):
            attempt("SAB rd@0x%08X (running)" % addr, lambda a=addr: sab_read(a))

        for hv in (1, 0):
            attempt("halt(%d)" % hv, lambda v=hv: avr32.halt(v))
            time.sleep(0.5)
            attempt("  step", lambda: "0x%08X" % avr32.step())
            for addr in (0x80000000, 0x00000000):
                attempt("  SAB rd@0x%08X" % addr, lambda a=addr: sab_read(a))

        attempt("BLOCK rd64@0", lambda: bytes(avr32.memory_read(
            avr32.AVR32_MEMTYPE_BLOCK, 0x00000000, 64)).hex())
    finally:
        try:
            if avr32 is not None:
                avr32.deactivate_physical()
        except Exception:
            pass
        housekeeper.end_session()
        transport.disconnect()


if __name__ == "__main__":
    sys.exit(main())
