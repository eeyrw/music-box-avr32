"""Reset a JTAGICE3 through the documented housekeeping command.

This is useful when the tool has re-enumerated with an empty product string
but its HID OUT endpoint is still accepting commands.  The command maps to
CMD_HOUSEKEEPING_END_SESSION with Reset=1 (EDBG DS50002630A section 5.5.6.2),
which makes the tool reboot and re-enumerate.

It cannot recover a HID endpoint that has already stalled (hid.write() returns
-1); in that case the USB device must be re-enumerated by the OS/hardware.
"""
import argparse
import sys

from pymcuprog.backend import Backend
from pymcuprog.pymcuprog_errors import PymcuprogToolConnectionError
from pymcuprog.toolconnection import ToolUsbHidConnection


def main(argv=None):
    parser = argparse.ArgumentParser(description="Reset JTAGICE3 via housekeeping END_SESSION")
    parser.add_argument('-t', '--tool', default='jtagice3')
    parser.add_argument('-s', '--serialnumber', default=None)
    args = parser.parse_args(argv)

    backend = Backend()
    try:
        backend.connect_to_tool(ToolUsbHidConnection(serialnumber=args.serialnumber,
                                                     tool_name=args.tool))
    except PymcuprogToolConnectionError as exc:
        print("Unable to connect: {}".format(exc))
        return 1

    try:
        print("Sending CMD_HOUSEKEEPING_END_SESSION (Reset=1)...")
        backend.reboot_tool()
        print("Reset command sent. Wait a few seconds for the tool to re-enumerate.")
        return 0
    except Exception as exc:  # pylint: disable=broad-except
        print("Reset failed: {}: {}".format(type(exc).__name__, exc))
        return 1


if __name__ == '__main__':
    sys.exit(main())
