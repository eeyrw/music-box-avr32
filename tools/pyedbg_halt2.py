"""Find the halt/reset sequence that puts the AVR32 core in debug mode."""
import logging
import sys
import time

from pyedbglib.hidtransport.hidtransportfactory import hid_transport
from pyedbglib.protocols.housekeepingprotocol import Jtagice3HousekeepingProtocol
from pyedbglib.protocols.avr32protocol import Avr32Protocol

logging.basicConfig(level=logging.CRITICAL)


def attempt(label, fn):
    try:
        result = fn()
        print("%-30s OK  %r" % (label, result))
        return True, result
    except Exception as exc:
        print("%-30s ERR %r" % (label, exc))
        return False, None


def main():
    transport = hid_transport()
    transport.connect()
    housekeeper = Jtagice3HousekeepingProtocol(transport)
    housekeeper.start_session()
    avr32 = None
    try:
        avr32 = Avr32Protocol(transport)
        attempt("activate(reset=False)",
                lambda: bytes(avr32.activate_physical(False)).hex())

        def probe(tag):
            for addr in (0x00000000, 0x00000004, 0x80000000, 0x80000004):
                attempt("  %s rd@0x%08X" % (tag, addr),
                        lambda a=addr: bytes(avr32.memory_read(
                            avr32.AVR32_MEMTYPE_MEMORY_SERVICE, a, 4)).hex())
            # try register file word 0..8 (PC may live here)
            for reg in range(0, 36, 4):
                attempt("  %s REGFILE+%d" % (tag, reg),
                        lambda r=reg: bytes(avr32.memory_read(
                            avr32.AVR32_MEMTYPE_REGFILE, r, 4)).hex())

        for hv in (0, 1, 2, 3):
            attempt("halt(%d)" % hv, lambda v=hv: avr32.halt(v))
            time.sleep(0.3)
            attempt("  step", lambda: "0x%08X" % avr32.step())
            probe("h%d" % hv)

        attempt("deactivate", avr32.deactivate_physical)
        attempt("activate(reset=True)",
                lambda: bytes(avr32.activate_physical(True)).hex())
        for hv in (0, 1):
            attempt("halt(%d) after reset" % hv, lambda v=hv: avr32.halt(v))
            time.sleep(0.3)
            attempt("  step", lambda: "0x%08X" % avr32.step())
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
