"""Try the aWire physical interface (0x07) for AVR32 UC3 debugging."""
import logging
import sys
import time

from pyedbglib.hidtransport.hidtransportfactory import hid_transport
from pyedbglib.protocols.housekeepingprotocol import Jtagice3HousekeepingProtocol
from pyedbglib.protocols.avr32protocol import Avr32Protocol
from pyedbglib.protocols.avr32protocolerrors import AVR32_ERRORS

logging.basicConfig(level=logging.CRITICAL)


def show(label, fn):
    try:
        print("%-30s OK  %r" % (label, fn()))
        return True
    except Exception as exc:
        code = getattr(exc, "code", None)
        print("%-30s ERR 0x%02X %s" % (label,
                                       code if isinstance(code, int) else 0,
                                       AVR32_ERRORS.get(code, "?") if isinstance(code, int) else "?"))
        return False


def main():
    transport = hid_transport()
    transport.connect()
    housekeeper = Jtagice3HousekeepingProtocol(transport)
    housekeeper.start_session()
    avr32 = None
    try:
        avr32 = Avr32Protocol(transport)
        for phys in (0x07, 0x04):
            name = "aWire" if phys == 0x07 else "JTAG"
            print("===== %s =====" % name)
            try:
                avr32.deactivate_physical()
            except Exception:
                pass
            show("set physical", lambda p=phys: avr32.set_byte(0x80, 0x00, p))
            if phys == 0x07:
                show("set max baud", lambda: avr32.set_le16(0x80, 0x02, 1000))
            else:
                show("set clock", lambda: avr32.set_le16(0x80, 0x01, 1000))
            show("activate", lambda: bytes(avr32.activate_physical(False)).hex())
            show("  SAB@0", lambda: bytes(avr32.memory_read(
                avr32.AVR32_MEMTYPE_SAB, 0, 4)).hex())
            show("  halt(1)", lambda: avr32.halt(1))
            time.sleep(0.2)
            show("  step", lambda: "0x%08X" % avr32.step())
            show("  halt(0)", lambda: avr32.halt(0))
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
