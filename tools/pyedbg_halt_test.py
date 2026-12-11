"""Experiment: get the AVR32 core into debug mode, then read PC/SRAM."""
import logging
import sys
import time

from pyedbglib.hidtransport.hidtransportfactory import hid_transport
from pyedbglib.protocols.housekeepingprotocol import Jtagice3HousekeepingProtocol
from pyedbglib.protocols.avr32protocol import Avr32Protocol

logging.basicConfig(level=logging.WARNING,
                    format="%(levelname)s %(name)s: %(message)s")


def attempt(label, fn):
    try:
        result = fn()
        print("%-28s OK  %r" % (label, result))
        return True, result
    except Exception as exc:
        print("%-28s ERR %r" % (label, exc))
        return False, None


def main():
    transport = hid_transport()
    transport.connect()
    housekeeper = Jtagice3HousekeepingProtocol(transport)
    housekeeper.start_session()
    avr32 = None
    try:
        avr32 = Avr32Protocol(transport)
        attempt("activate(reset=False)", lambda: bytes(avr32.activate_physical(False)).hex())

        for reset_val in (None, 0, 1):
            if reset_val is not None:
                attempt("reset(%d)" % reset_val, lambda v=reset_val: avr32.reset(v))
                time.sleep(0.2)
            for halt_val in (1, 0, 2):
                ok, _ = attempt("halt(%d)" % halt_val,
                                lambda v=halt_val: avr32.halt(v))
                time.sleep(0.2)
                attempt("  step", lambda: "0x%08X" % avr32.step())
                for memname, mt in (("MEMSRV", avr32.AVR32_MEMTYPE_MEMORY_SERVICE),
                                    ("SAB", avr32.AVR32_MEMTYPE_SAB)):
                    for n in (4, 8, 16):
                        attempt("  %s rd%d@0" % (memname, n),
                                lambda m=mt, k=n: bytes(avr32.memory_read(m, 0, k)).hex())
                if ok:
                    break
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
