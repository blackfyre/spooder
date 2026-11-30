"""Host test of sbom.py's parsing and checks: run first by `mise run sbom`."""

import unittest

import sbom

SHA = "a1438dff1d38bd9c65dbd693f0e5db4b9ae91779"


class SubmoduleTest(unittest.TestCase):
    def test_status_states_and_paths(self):
        text = (f" {SHA} external/pico-sdk (2.2.0)\n-{SHA} external/pico-sdk/lib/lwip\n"
                f"+{SHA} external/LovyanGFX (1.2.32)\n")
        self.assertEqual(
            sbom.parse_submodule_status(text),
            [(" ", SHA, "external/pico-sdk"), ("-", SHA, "external/pico-sdk/lib/lwip"),
             ("+", SHA, "external/LovyanGFX")],
        )

    def test_unreadable_status_fails(self):
        with self.assertRaises(sbom.SbomError):
            sbom.parse_submodule_status("garbage\n")

    def test_gitmodules_maps_path_to_url(self):
        text = ("submodule.tinyusb.path=lib/tinyusb\nsubmodule.tinyusb.url=https://github.com/hathach/tinyusb.git\n"
                "core.bare=false\n")
        self.assertEqual(sbom.parse_gitmodules(text), {"lib/tinyusb": "https://github.com/hathach/tinyusb.git"})

    def test_gitmodules_without_url_fails(self):
        with self.assertRaises(sbom.SbomError):
            sbom.parse_gitmodules("submodule.x.path=x\n")

    def test_github_repo_strips_dot_git(self):
        self.assertEqual(sbom.github_repo("https://github.com/espressif/arduino-esp32.git"),
                         ("espressif", "arduino-esp32"))
        with self.assertRaises(sbom.SbomError):
            sbom.github_repo("../btstack")

    def test_setup_nested_paths_or_all(self):
        commands = [
            "git submodule update --init external/pico-sdk external/pimoroni-pico",
            "git -C external/pico-sdk submodule update --init lib/tinyusb",
            "git -C external/bluepad32-template submodule update --init --depth 1",
        ]
        self.assertEqual(sbom.setup_nested(commands),
                         {"external/pico-sdk": ["lib/tinyusb"], "external/bluepad32-template": None})

    def test_referenced_submodules(self):
        cmake = ("set(BP32_TEMPLATE ${SPOODER_ROOT}/external/bluepad32-template)\n"
                 "set(ENV{BTSTACK_ROOT} ${BP32_TEMPLATE}/external/btstack)\n  ${SPOODER_ROOT}/external/LovyanGFX\n")
        self.assertEqual(sbom.referenced_submodules(cmake, r"\$\{SPOODER_ROOT\}"),
                         ["external/LovyanGFX", "external/bluepad32-template"])


class PlatformTest(unittest.TestCase):
    URL = "https://github.com/pioarduino/platform-espressif32/releases/download/55.03.31-2/platform-espressif32.zip"

    def test_platform_release(self):
        ini = f"[env:ttgo]\n; comment\nplatform = {self.URL}\nboard = x\n"
        self.assertEqual(sbom.github_release(sbom.platform_url(ini)),
                         ("pioarduino", "platform-espressif32", "55.03.31-2"))

    def test_unpinned_platform_fails(self):
        with self.assertRaises(sbom.SbomError):
            sbom.github_release("espressif32")
        with self.assertRaises(sbom.SbomError):
            sbom.platform_url("[env]\nboard = x\n")


class ContainerfileTest(unittest.TestCase):
    TEXT = """FROM --platform=linux/arm64 docker.io/library/debian:bullseye-slim@sha256:""" + "e" * 64 + """
ARG SNAPSHOT=20260824T000000Z
ARG GO_VERSION=1.27.1
ARG GO_SHA256=3450
RUN printf '%s\\n' \\
      "deb [check-valid-until=no] http://snapshot.debian.org/archive/debian/${SNAPSHOT} bullseye main" \\
 && apt-get -o Acquire::Retries=5 update \\
 && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \\
      ca-certificates gcc \\
      libsdl2-dev \\
 && rm -rf /var/lib/apt/lists/*
RUN curl -fsSLo /tmp/go.tar.gz "https://go.dev/dl/go${GO_VERSION}.linux-arm64.tar.gz"
ENV PATH=/usr/local/go/bin:$PATH \\
    CGO_ENABLED=1
"""

    def test_pins(self):
        pins = sbom.parse_containerfile(self.TEXT)
        self.assertEqual((pins["goos"], pins["goarch"], pins["cgo"]), ("linux", "arm64", "1"))
        self.assertEqual((pins["image"], pins["tag"], pins["digest"]),
                         ("docker.io/library/debian", "bullseye-slim", "sha256:" + "e" * 64))
        self.assertEqual(pins["packages"], ["ca-certificates", "gcc", "libsdl2-dev"])
        self.assertEqual((pins["snapshot"], pins["suite"]), ("20260824T000000Z", "bullseye"))
        self.assertEqual(pins["go_url"], "https://go.dev/dl/go1.27.1.linux-arm64.tar.gz")

    def test_image_without_digest_fails(self):
        with self.assertRaises(sbom.SbomError):
            sbom.parse_containerfile(self.TEXT.replace("@sha256:" + "e" * 64, ""))

    def test_fork_script(self):
        text = "module=github.com/x/y/v2\nversion=v2.26.6\nroot=$(pwd)\npatch=$root/desktop/p.patch\n"
        self.assertEqual(sbom.parse_fork_script(text), ("github.com/x/y/v2", "v2.26.6", "desktop/p.patch"))


class CheckTest(unittest.TestCase):
    def doc(self):
        return {
            "bomFormat": "CycloneDX", "specVersion": "1.6",
            "metadata": {"component": {"name": "m", "properties": [{"name": sbom.GIT_DESCRIBE, "value": "abc"}]}},
            "components": [{"bom-ref": "a"}, {"bom-ref": "b"}],
        }

    def test_complete_document_passes(self):
        self.assertEqual(sbom.check_bom(self.doc(), {"a", "b"}), [])

    def test_missing_component_and_describe_fail(self):
        doc = self.doc()
        doc["metadata"]["component"]["properties"] = []
        self.assertEqual(sbom.check_bom(doc, {"a", "c"}),
                         [f"no {sbom.GIT_DESCRIBE} property", "missing component c"])

    def test_empty_document_fails(self):
        self.assertTrue(sbom.check_bom({}, set()))

    def test_mise_version_table_and_missing(self):
        mise = {"tools": {"go": "1.27.1", "pipx:platformio": {"version": "6.2.0"}}}
        self.assertEqual(sbom.mise_tool_version(mise, "pipx:platformio"), "6.2.0")
        with self.assertRaises(sbom.SbomError):
            sbom.mise_tool_version(mise, "cmake")


if __name__ == "__main__":
    unittest.main()
