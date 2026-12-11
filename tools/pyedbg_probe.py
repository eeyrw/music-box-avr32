"""Probe AVR32 over JTAGICE3 using pyedbglib's Avr32Protocol."""
import logging
import sys

from pyedbglib.hidtransport.hidtransportfactory import hid_transport
from pyedbglib.protocols.housekeepingprotocol import Jtagice3HousekeepingProtocol
from pyedbglib.protocols.avr32protocol import Avr32Protocol

logging.basicConfig(level=logging.INFO,
                    format="%(levelname)s %(name)s: %(message)s")


def attempt(label, fn):
    try:
        result = fn()
        print("%s -> %r" % (label, result))
        return result
    except Exception as exc:
        print("%s failed: %r" % (label, exc))
        return None


def main():
    transport = hid_transport()
    transport.connect()
    housekeeper = Jtagice3HousekeepingProtocol(transport)
    housekeeper.start_session()
    avr32 = None
    try:
        hk = Jtagice3HousekeepingProtocol
        major = housekeeper.get_byte(hk.HOUSEKEEPING_CONTEXT_CONFIG,
                                     hk.HOUSEKEEPING_CONFIG_FWREV_MAJ)
        minor = housekeeper.get_byte(hk.HOUSEKEEPING_CONTEXT_CONFIG,
                                     hk.HOUSEKEEPING_CONFIG_FWREV_MIN)
        build = housekeeper.get_le16(hk.HOUSEKEEPING_CONTEXT_CONFIG,
                                     hk.HOUSEKEEPING_CONFIG_BUILD)
        vtref = housekeeper.get_le16(hk.HOUSEKEEPING_CONTEXT_ANALOG,
                                     hk.HOUSEKEEPING_ANALOG_VTREF)
        print("fw=%d.%d.%d vtref=%.3fV" % (major, minor, build, vtref / 1000.0))

        avr32 = Avr32Protocol(transport)
        dev_id = attempt("activate_physical", avr32.activate_physical)
        if dev_id:
            print("  chip id (LE) = 0x%08X" % int.from_bytes(bytes(dev_id)[:4], "little"))
        attempt("get_id", lambda: bytes(avr32.get_id()).hex())

        attempt("halt(1)", lambda: avr32.halt(1))
        attempt("step", lambda: "0x%08X" % avr32.step())

        for name, memtype in (("SAB", avr32.AVR32_MEMTYPE_SAB),
                              ("MEMSRV", avr32.AVR32_MEMTYPE_MEMORY_SERVICE),
                              ("NEXUS", avr32.AVR32_MEMTYPE_NEXUS),
                              ("REGFILE", avr32.AVR32_MEMTYPE_REGFILE),
                              ("SYSREG", avr32.AVR32_MEMTYPE_SYSREG)):
            for addr in (0x00000000, 0x80000000):
                attempt("%s @0x%08X" % (name, addr),
                        lambda mt=memtype, a=addr: bytes(avr32.memory_read(mt, a, 32)).hex())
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
