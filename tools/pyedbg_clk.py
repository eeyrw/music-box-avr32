"""Try different JTAG clocks to get debug mode working."""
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
        for clk in (100, 400, 1000):
            print("===== JTAG clock %d kHz =====" % clk)
            try:
                avr32.deactivate_physical()
            except Exception:
                pass
            show("set physical", lambda: avr32.set_byte(0x80, 0x00, 0x04))
            show("set clock", lambda c=clk: avr32.set_le16(0x80, 0x01, c))
            show("set daisy", lambda: avr32.set_le32(0x80, 0x03, 0))
            show("activate", lambda: bytes(avr32.activate_physical(False)).hex())
            show("  SAB@0", lambda: bytes(avr32.memory_read(
                avr32.AVR32_MEMTYPE_SAB, 0, 4)).hex())
            show("  NEXUS[0]", lambda: bytes(avr32.memory_read(
                avr32.AVR32_MEMTYPE_NEXUS, 0, 4)).hex())
            show("  halt(1)", lambda: avr32.halt(1))
            for _ in range(5):
                time.sleep(0.2)
                if show("  step", lambda: "0x%08X" % avr32.step()):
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
