"""Host test of config.h's battery divider checks: run with `mise run test-robot-build`.

Compiles config.h (syntax only, with the host C++ compiler) against the example
power limits plus each battery configuration, and expects the bad ones to fail
the build (controller-link, Battery voltage sensing, scenario Bad configuration).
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


def compiler():
    for name in ("g++", "c++", "clang++"):
        path = shutil.which(name)
        if path:
            return path
    raise AssertionError("no host C++ compiler (g++, c++ or clang++) on PATH: config.h's checks cannot be tested")


class BatteryConfigTest(unittest.TestCase):
    def build(self, *lines):
        """Whether config.h compiles with the example limits and @p lines appended."""
        with open(EXAMPLE) as f:
            limits = f.read()
        with tempfile.TemporaryDirectory() as d:
            header = os.path.join(d, "limits.h")
            with open(header, "w") as f:
                # Only the test's own battery macros, whatever the example defines.
                f.write(limits + "\n#undef SPOODER_BATTERY_ADC_PIN\n#undef SPOODER_BATTERY_DIVIDER_RATIO\n"
                        + "\n".join(lines) + "\n")
            unit = os.path.join(d, "unit.cpp")
            with open(unit, "w") as f:
                f.write('#include "config.h"\n')
            result = subprocess.run(
                [compiler(), "-std=c++17", "-fsyntax-only", "-Wall", "-Wextra", "-Werror", "-I", SRC, "-I", CORE,
                 '-DSPOODER_POWER_LIMITS_HEADER="%s"' % header, unit],
                capture_output=True, text=True)
            return result.returncode == 0, result.stderr

    def assertBuilds(self, *lines):
        ok, err = self.build(*lines)
        self.assertTrue(ok, err)

    def assertFails(self, needle, *lines):
        ok, err = self.build(*lines)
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


if __name__ == "__main__":
    unittest.main()
