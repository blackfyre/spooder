"""Choose the bridge's serial port for `mise run upload-bridge` and
`monitor-bridge`, and print it.

BRIDGE_PORT, when set, is used as given. Otherwise the port is the one
Espressif USB device under /dev/serial/by-id (the ESP32-S3's USB-Serial-JTAG on
the bridge's USB-C port); none or several fail, so a fixed /dev/ttyACM* that
could be the Servo 2040 is never flashed by mistake. choose() is plain Python
over an injected listing, host-tested by test_bridge_port.py.
"""

import os
import sys

BY_ID = "/dev/serial/by-id"
ESPRESSIF_PREFIX = "usb-Espressif"


class PortError(Exception):
    """No single bridge port could be chosen; the message says why."""


def choose(listing, bridge_port):
    """Return the bridge's port from the names in /dev/serial/by-id and BRIDGE_PORT.

    listing: the directory's entry names (empty when it does not exist);
    bridge_port: the BRIDGE_PORT value, or None or "" when unset.
    """
    if bridge_port:
        return bridge_port
    found = sorted(name for name in listing if name.startswith(ESPRESSIF_PREFIX))
    if not found:
        raise PortError(
            "no Espressif USB device in %s: plug the bridge's USB-C port in, or set BRIDGE_PORT" % BY_ID
        )
    if len(found) > 1:
        raise PortError(
            "several Espressif USB devices in %s: %s; set BRIDGE_PORT to the bridge's"
            % (BY_ID, ", ".join(os.path.join(BY_ID, name) for name in found))
        )
    return os.path.join(BY_ID, found[0])


def main():
    try:
        listing = os.listdir(BY_ID)
    except FileNotFoundError:
        listing = []
    try:
        print(choose(listing, os.environ.get("BRIDGE_PORT")))
    except PortError as exc:
        sys.stderr.write("bridge port: %s\n" % exc)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
