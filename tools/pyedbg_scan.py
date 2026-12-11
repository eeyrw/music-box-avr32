"""Map MEMORY_SERVICE addressing and print real AVR32 failure codes."""
import logging
import sys
import time

from pyedbglib.hidtransport.hidtransportfactory import hid_transport
from pyedbglib.protocols.housekeepingprotocol import Jtagice3HousekeepingProtocol
from pyedbglib.protocols.avr32protocol import Avr32Protocol
from pyedbglib.protocols.avr32protocolerrors import AVR32_ERRORS

logging.basicConfig(level=logging.CRITICAL)


def attempt(label, fn):
    try:
        result = fn()
        print("%-32s OK  %r" % (label, result))
        return True, result
    except Exception as exc:
        code = getattr(exc, "code", None)
        text = AVR32_ERRORS.get(code, "?") if isinstance(code, int) else "?"
        print("%-32s ERR code=0x%02X %s" % (label, code if isinstance(code, int) else 0, text))
        return False, None


def main():
    transport = hid_transport()
    transport.connect()
    housekeeper = Jtagice3HousekeepingProtocol(transport)
    housekeeper.start_session()
    avr32 = None
    try:
        avr32 = Avr32Protocol(transport)
        avr32.set_byte(0x80, 0x00, 0x04)
        avr32.set_le16(0x80, 0x01, 1000)
        attempt("activate", lambda: bytes(avr32.activate_physical(False)).hex())

        def rd(mt, addr, n=4):
            return bytes(avr32.memory_read(mt, addr, n)).hex()

        print("--- MEMORY_SERVICE scan (index -> word) ---")
        for ind in (0, 1, 2, 3, 4, 5, 8, 0x10, 0x40, 0x100, 0x400,
                    0x1000, 0x2000, 0x4000, 0x6000):
            attempt("MEMSRV[0x%X]" % ind,
                    lambda i=ind: rd(avr32.AVR32_MEMTYPE_MEMORY_SERVICE, i))

        print("--- SAB / halt / regfile ---")
        attempt("SAB@0x0", lambda: rd(avr32.AVR32_MEMTYPE_SAB, 0x0))
        attempt("SAB@0x80000000", lambda: rd(avr32.AVR32_MEMTYPE_SAB, 0x80000000))
        attempt("halt(1)", lambda: avr32.halt(1))
        time.sleep(0.5)
        attempt("step", lambda: "0x%08X" % avr32.step())
        attempt("SAB@0x0 after halt", lambda: rd(avr32.AVR32_MEMTYPE_SAB, 0x0))
        for reg in (0, 4, 8, 12, 16, 20, 24, 28, 32, 36):
            attempt("REGFILE[%d]" % reg,
                    lambda r=reg: rd(avr32.AVR32_MEMTYPE_REGFILE, r))
        for sreg in (0, 4, 8, 12):
            attempt("SYSREG[%d]" % sreg,
                    lambda r=sreg: rd(avr32.AVR32_MEMTYPE_SYSREG, r))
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
