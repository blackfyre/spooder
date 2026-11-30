"""Host test of config.h's battery divider and battery limit checks: run with `mise run test-robot-build`.

Compiles config.h (syntax only, with the host C++ compiler) against the example
power limits plus each battery configuration, and expects the bad ones to fail
the build (controller-link, Battery voltage sensing, scenario Bad configuration;
power-protection, Battery limits).
"""

import os
import shutil
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.normpath(os.path.join(HERE, "..", "src"))
CORE = os.path.normpath(os.path.join(HERE, "..", "..", "..", "core"))
EXAMPLE = os.path.join(SRC, "power_limits.example.h")
TRACKED = os.path.join(SRC, "power_limits.h")
# The virtual robot simulates a pack and needs the battery limits in any case.
VIRTUAL_ROBOT = os.path.normpath(os.path.join(HERE, "..", "..", "..", "tools", "virtual-robot", "src"))

DIVIDER = ("#define SPOODER_BATTERY_ADC_PIN 28", "#define SPOODER_BATTERY_DIVIDER_RATIO 0.2368f")
BATTERY_LIMITS = ("SPOODER_BATTERY_CELLS", "SPOODER_BATTERY_WARN_CELL_V", "SPOODER_BATTERY_SHUTDOWN_CELL_V",
                  "SPOODER_BATTERY_RESTORE_CELL_V", "SPOODER_BATTERY_DEBOUNCE_MS")


def redefine(name, value):
    return "#undef %s\n#define %s %s" % (name, name, value)


def without_battery_limits():
    return tuple("#undef " + name for name in BATTERY_LIMITS)


def compiler():
    for name in ("g++", "c++", "clang++"):
        path = shutil.which(name)
        if path:
            return path
    raise AssertionError("no host C++ compiler (g++, c++ or clang++) on PATH: config.h's checks cannot be tested")


class BatteryConfigTest(unittest.TestCase):
    def build(self, *lines, source=EXAMPLE, raw=False, virtual_robot=False):
        """Whether config.h compiles with the @p source limits and @p lines appended.

        Unless @p raw, the divider macros are undefined first, so only the test's own count. With
        @p virtual_robot, the virtual robot's main.cpp is compiled in place of config.h alone."""
        with open(source) as f:
            limits = f.read()
        with tempfile.TemporaryDirectory() as d:
            header = os.path.join(d, "limits.h")
            with open(header, "w") as f:
                reset = "" if raw else "\n#undef SPOODER_BATTERY_ADC_PIN\n#undef SPOODER_BATTERY_DIVIDER_RATIO\n"
                f.write(limits + reset + "\n".join(lines) + "\n")
            unit = os.path.join(d, "unit.cpp")
            with open(unit, "w") as f:
                f.write('#include "config.h"\n')
            if virtual_robot:
                unit = os.path.join(VIRTUAL_ROBOT, "main.cpp")
            result = subprocess.run(
                [compiler(), "-std=c++17", "-fsyntax-only", "-Wall", "-Wextra", "-Werror", "-I", SRC, "-I", CORE,
                 "-I", VIRTUAL_ROBOT, '-DSPOODER_POWER_LIMITS_HEADER="%s"' % header,
                 '-DSPOODER_SERVO_PROFILE="MG996R"', unit],
                capture_output=True, text=True)
            return result.returncode == 0, result.stderr

    def assertBuilds(self, *lines, **kw):
        ok, err = self.build(*lines, **kw)
        self.assertTrue(ok, err)

    def assertFails(self, needle, *lines, **kw):
        ok, err = self.build(*lines, **kw)
        self.assertFalse(ok, "built with %r" % (lines,))
        self.assertIn(needle, err)

    def test_without_a_divider_builds(self):
        self.assertBuilds()

    def test_the_documented_divider_builds(self):
        self.assertBuilds("#define SPOODER_BATTERY_ADC_PIN 28", "#define SPOODER_BATTERY_DIVIDER_RATIO 0.2368f")

    def test_only_the_pin_fails(self):
        self.assertFails("or neither", "#define SPOODER_BATTERY_ADC_PIN 28")

    def test_only_the_ratio_fails(self):
        self.assertFails("or neither", "#define SPOODER_BATTERY_DIVIDER_RATIO 0.2368f")

    def test_another_pin_fails(self):
        for pin in ("26", "27", "29", "28.7", "1 ? 27 : 28"):
            with self.subTest(pin=pin):
                self.assertFails("GPIO28", "#define SPOODER_BATTERY_ADC_PIN " + pin,
                                 "#define SPOODER_BATTERY_DIVIDER_RATIO 0.2368f")

    def test_a_ratio_outside_0_and_1_fails(self):
        for ratio in ("0.0f", "1.0f", "1.2f", "-0.2f"):
            with self.subTest(ratio=ratio):
                self.assertFails("between 0 and 1", "#define SPOODER_BATTERY_ADC_PIN 28",
                                 "#define SPOODER_BATTERY_DIVIDER_RATIO " + ratio)


    # --- battery limits (power-protection, Battery limits) ---

    def test_the_default_limits_build_with_and_without_the_divider(self):
        for source in (EXAMPLE, TRACKED):
            with self.subTest(source=os.path.basename(source)):
                self.assertBuilds(source=source)
                self.assertBuilds(*DIVIDER, source=source)

    def test_either_file_with_its_divider_uncommented_builds(self):
        for source in (EXAMPLE, TRACKED):
            with self.subTest(source=os.path.basename(source)):
                with open(source) as f:
                    text = f.read()
                for line in DIVIDER:
                    self.assertIn("// " + line, text)
                with tempfile.TemporaryDirectory() as d:
                    copy = os.path.join(d, "power_limits.h")
                    with open(copy, "w") as f:
                        for line in DIVIDER:
                            text = text.replace("// " + line, line)
                        f.write(text)
                    self.assertBuilds(source=copy, raw=True)

    def test_the_divider_without_the_battery_limits_fails_naming_them(self):
        ok, err = self.build(*(without_battery_limits() + DIVIDER))
        self.assertFalse(ok, "built without the battery limits")
        for name in BATTERY_LIMITS:
            self.assertIn(name, err)

    def test_no_divider_and_no_battery_limits_builds(self):
        self.assertBuilds(*without_battery_limits())

    def test_the_virtual_robot_builds_with_either_file(self):
        for source in (EXAMPLE, TRACKED):
            with self.subTest(source=os.path.basename(source)):
                self.assertBuilds(source=source, virtual_robot=True)

    def test_the_virtual_robot_without_the_battery_limits_fails_naming_them(self):
        ok, err = self.build(*without_battery_limits(), source=TRACKED, virtual_robot=True)
        self.assertFalse(ok, "the virtual robot built without the battery limits")
        for name in BATTERY_LIMITS:
            self.assertIn(name, err)

    def test_some_battery_limits_missing_fails(self):
        self.assertFails("SPOODER_BATTERY_DEBOUNCE_MS", "#undef SPOODER_BATTERY_DEBOUNCE_MS")

    def test_the_warning_at_the_shutdown_voltage_fails(self):
        self.assertFails("out of order", redefine("SPOODER_BATTERY_WARN_CELL_V", "3.50f"))

    def test_the_restore_at_the_warning_voltage_fails(self):
        self.assertFails("out of order", redefine("SPOODER_BATTERY_RESTORE_CELL_V", "3.60f"))

    def test_a_restore_above_4_2_V_fails(self):
        self.assertFails("at most 4.2 V", redefine("SPOODER_BATTERY_RESTORE_CELL_V", "4.25f"))

    def test_a_shutdown_below_3_0_V_fails(self):
        self.assertFails("at least 3.0 V", redefine("SPOODER_BATTERY_SHUTDOWN_CELL_V", "2.9f"))

    def test_4_cells_with_the_specified_divider_fail(self):
        self.assertFails("full scale", redefine("SPOODER_BATTERY_CELLS", "4"), *DIVIDER)

    def test_3_cells_with_the_specified_divider_build(self):
        self.assertBuilds(redefine("SPOODER_BATTERY_CELLS", "3"), *DIVIDER)

    def test_a_cell_count_outside_1_to_4_fails(self):
        for cells in ("0", "5"):
            with self.subTest(cells=cells):
                self.assertFails("1 to 4 cells", redefine("SPOODER_BATTERY_CELLS", cells))

    def test_a_debounce_outside_1_to_30_s_fails(self):
        for ms in ("999u", "30001u"):
            with self.subTest(ms=ms):
                self.assertFails("1 s to 30 s", redefine("SPOODER_BATTERY_DEBOUNCE_MS", ms))


if __name__ == "__main__":
    unittest.main()
