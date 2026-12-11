"""Release /RESET and resume the AVR32 core via EDBG."""
import logging
import sys
import time

from pyedbglib.hidtransport.hidtransportfactory import hid_transport
from pyedbglib.protocols.housekeepingprotocol import Jtagice3HousekeepingProtocol
from pyedbglib.protocols.avr32protocol import Avr32Protocol

logging.basicConfig(level=logging.CRITICAL)


def main():
    transport = hid_transport()
    transport.connect()
    housekeeper = Jtagice3HousekeepingProtocol(transport)
    housekeeper.start_session()
    avr32 = None
    try:
        avr32 = Avr32Protocol(transport)
        print("physical", avr32.set_byte(0x80, 0x00, 0x04))
        print("clock", avr32.set_le16(0x80, 0x01, 1000))
        try:
            print("ext_reset release", avr32.set_byte(0x80, 0x0C, 0x00))
        except Exception as exc:
            print("ext_reset err", exc)
        print("activate", bytes(avr32.activate_physical(False)).hex())
        print("halt(0) resume", avr32.halt(0))
        time.sleep(1.0)
        print("deactivate", avr32.deactivate_physical())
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
