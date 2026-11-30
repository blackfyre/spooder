"""Host test of bridge_port.py: run with `mise run test-bridge-build`."""

import unittest

import bridge_port

SERVO2040 = "usb-Pimoroni_Servo_2040_E6614C311B4C6A2A-if00"
BRIDGE = "usb-Espressif_USB_JTAG_serial_debug_unit_F0:9E:9E:12:34:56-if00"
OTHER_BRIDGE = "usb-Espressif_USB_JTAG_serial_debug_unit_F0:9E:9E:65:43:21-if00"


class ChooseTest(unittest.TestCase):
    def test_no_device_fails(self):
        with self.assertRaisesRegex(bridge_port.PortError, "no Espressif USB device"):
            bridge_port.choose([], None)

    def test_servo2040_alone_fails(self):
        with self.assertRaisesRegex(bridge_port.PortError, "no Espressif USB device"):
            bridge_port.choose([SERVO2040], None)

    def test_one_espressif_device_is_chosen(self):
        self.assertEqual(bridge_port.choose([SERVO2040, BRIDGE], None), "/dev/serial/by-id/" + BRIDGE)

    def test_two_espressif_devices_fail_naming_both(self):
        with self.assertRaises(bridge_port.PortError) as caught:
            bridge_port.choose([BRIDGE, SERVO2040, OTHER_BRIDGE], None)
        message = str(caught.exception)
        self.assertIn("several", message)
        self.assertIn("/dev/serial/by-id/" + BRIDGE, message)
        self.assertIn("/dev/serial/by-id/" + OTHER_BRIDGE, message)

    def test_bridge_port_is_used_as_given(self):
        self.assertEqual(bridge_port.choose([BRIDGE, OTHER_BRIDGE], "/dev/ttyACM3"), "/dev/ttyACM3")
        self.assertEqual(bridge_port.choose([], "/dev/ttyACM3"), "/dev/ttyACM3")

    def test_empty_bridge_port_counts_as_unset(self):
        self.assertEqual(bridge_port.choose([BRIDGE], ""), "/dev/serial/by-id/" + BRIDGE)


if __name__ == "__main__":
    unittest.main()
