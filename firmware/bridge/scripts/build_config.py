"""Check that the bridge was configured for its board, the Waveshare ESP32-S3-Touch-LCD-3.5.

Reads the build's own configuration (config/sdkconfig.json in the build
directory), not sdkconfig.defaults: a generated sdkconfig.<env> left over from
an earlier configuration silently overrides the defaults.

Plain Python with no SCons or ESP-IDF imports, so the host test can run it.
check_image_size.py hooks it into the PlatformIO build.
"""

import json

# (what is required, sdkconfig.json key, required value). Kconfig leaves an
# option out of sdkconfig.json when it does not exist for the target (no octal
# PSRAM or USB-Serial-JTAG console on the ESP32), so a missing key differs too.
REQUIRED = (
    ("target ESP32-S3", "IDF_TARGET", "esp32s3"),
    ("16 MB flash", "ESPTOOLPY_FLASHSIZE", "16MB"),
    ("PSRAM enabled", "SPIRAM", True),
    ("PSRAM in octal mode", "SPIRAM_MODE_OCT", True),
    ("USB-Serial-JTAG console", "ESP_CONSOLE_USB_SERIAL_JTAG", True),
    ("Bluetooth disabled", "BT_ENABLED", False),
)


class CheckError(Exception):
    """The configuration is not the board's; the message names each differing option."""


def _show(value):
    return "missing" if value is _MISSING else json.dumps(value)


_MISSING = object()


def check(config):
    """Return a one-line summary, or raise CheckError naming every option that differs.

    config: the parsed sdkconfig.json (a dict of option names without CONFIG_).
    """
    if not isinstance(config, dict):
        raise CheckError("the configuration is not a JSON object")
    errors = []
    for what, key, wanted in REQUIRED:
        value = config.get(key, _MISSING)
        # A bool option must be the bool itself: 1 == True in Python.
        if value is _MISSING or type(value) is not type(wanted) or value != wanted:
            errors.append("CONFIG_%s is %s, needs %s (%s)" % (key, _show(value), json.dumps(wanted), what))
    if errors:
        raise CheckError("\n".join(errors))
    return "esp32s3, 16 MB flash, octal PSRAM, USB-Serial-JTAG console, Bluetooth disabled"


def check_file(path):
    """check() over the sdkconfig.json at path; a missing or unreadable file fails."""
    try:
        with open(path) as fp:
            config = json.load(fp)
    except OSError as exc:
        raise CheckError("cannot read the build configuration %s: %s" % (path, exc.strerror or exc))
    except ValueError as exc:
        raise CheckError("the build configuration %s is not valid JSON: %s" % (path, exc))
    return check(config)
