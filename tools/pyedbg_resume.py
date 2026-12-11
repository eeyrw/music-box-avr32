"""Resume the AVR32 core (Halt action 0x00) and release the debug session."""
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
        avr32.set_byte(0x80, 0x00, 0x04)
        avr32.set_le16(0x80, 0x01, 1000)
        print("activate", bytes(avr32.activate_physical(False)).hex())
        print("halt(1) ->", avr32.halt(1))
        time.sleep(0.1)
        print("halt(0) ->", avr32.halt(0))
        time.sleep(0.2)
        print("deactivate ->", avr32.deactivate_physical())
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
