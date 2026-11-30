"""Host test of build_config.py: run with `mise run test-bridge-build`."""

import json
import os
import tempfile
import unittest

import build_config

# The options as the board's build writes them to config/sdkconfig.json,
# with a few unrelated ones.
GOOD = {
    "IDF_TARGET": "esp32s3",
    "IDF_TARGET_ESP32S3": True,
    "ESPTOOLPY_FLASHSIZE": "16MB",
    "ESPTOOLPY_FLASHSIZE_16MB": True,
    "SPIRAM": True,
    "SPIRAM_MODE_OCT": True,
    "SPIRAM_MODE_QUAD": False,
    "ESP_CONSOLE_USB_SERIAL_JTAG": True,
    "ESP_CONSOLE_UART_DEFAULT": False,
    "BT_ENABLED": False,
    "FREERTOS_HZ": 1000,
}


def with_(**changes):
    config = dict(GOOD)
    for key, value in changes.items():
        if value is None:
            config.pop(key, None)
        else:
            config[key] = value
    return config


class CheckTest(unittest.TestCase):
    def assertFailsNaming(self, config, *keys):
        with self.assertRaises(build_config.CheckError) as caught:
            build_config.check(config)
        message = str(caught.exception)
        for key in keys:
            self.assertIn("CONFIG_" + key, message)
        self.assertEqual(len(message.splitlines()), len(keys), message)
        return message

    def test_board_configuration_passes(self):
        self.assertIn("esp32s3", build_config.check(GOOD))

    def test_every_required_option_is_checked(self):
        # One failing configuration per required option, so dropping one from
        # REQUIRED fails here as well as in its own test below.
        checked = [key for _what, key, _value in build_config.REQUIRED]
        self.assertEqual(
            checked,
            ["IDF_TARGET", "ESPTOOLPY_FLASHSIZE", "SPIRAM", "SPIRAM_MODE_OCT", "ESP_CONSOLE_USB_SERIAL_JTAG", "BT_ENABLED"],
        )

    def test_other_target_fails(self):
        self.assertFailsNaming(with_(IDF_TARGET="esp32"), "IDF_TARGET")

    def test_4mb_flash_fails(self):
        self.assertFailsNaming(with_(ESPTOOLPY_FLASHSIZE="4MB"), "ESPTOOLPY_FLASHSIZE")

    def test_psram_disabled_fails(self):
        self.assertFailsNaming(with_(SPIRAM=False), "SPIRAM")

    def test_quad_psram_fails(self):
        self.assertFailsNaming(with_(SPIRAM_MODE_OCT=False, SPIRAM_MODE_QUAD=True), "SPIRAM_MODE_OCT")

    def test_uart_console_fails(self):
        self.assertFailsNaming(with_(ESP_CONSOLE_USB_SERIAL_JTAG=False, ESP_CONSOLE_UART_DEFAULT=True), "ESP_CONSOLE_USB_SERIAL_JTAG")

    def test_bluetooth_enabled_fails(self):
        self.assertFailsNaming(with_(BT_ENABLED=True), "BT_ENABLED")

    def test_missing_option_fails(self):
        message = self.assertFailsNaming(with_(BT_ENABLED=None), "BT_ENABLED")
        self.assertIn("is missing", message)

    def test_integer_is_not_a_bool(self):
        self.assertFailsNaming(with_(SPIRAM=1, BT_ENABLED=0), "SPIRAM", "BT_ENABLED")

    def test_stale_esp32_configuration_names_flash_and_bluetooth(self):
        # What a configuration left over from the T-Display's ESP32 build gives.
        stale = {
            "IDF_TARGET": "esp32",
            "ESPTOOLPY_FLASHSIZE": "4MB",
            "SPIRAM": False,
            "ESP_CONSOLE_UART_DEFAULT": True,
            "BT_ENABLED": True,
        }
        self.assertFailsNaming(
            stale, "IDF_TARGET", "ESPTOOLPY_FLASHSIZE", "SPIRAM", "SPIRAM_MODE_OCT", "ESP_CONSOLE_USB_SERIAL_JTAG", "BT_ENABLED"
        )

    def test_not_an_object_fails(self):
        with self.assertRaisesRegex(build_config.CheckError, "not a JSON object"):
            build_config.check([])


class CheckFileTest(unittest.TestCase):
    def test_missing_file_fails(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "sdkconfig.json")
            with self.assertRaisesRegex(build_config.CheckError, "cannot read the build configuration"):
                build_config.check_file(path)

    def test_invalid_json_fails(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "sdkconfig.json")
            with open(path, "w") as fp:
                fp.write("{not json")
            with self.assertRaisesRegex(build_config.CheckError, "not valid JSON"):
                build_config.check_file(path)

    def test_board_file_passes(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "sdkconfig.json")
            with open(path, "w") as fp:
                json.dump(GOOD, fp)
            self.assertIn("Bluetooth disabled", build_config.check_file(path))


if __name__ == "__main__":
    unittest.main()
