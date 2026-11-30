#!/usr/bin/env python3
"""The release SBOMs (mise run sbom): one CycloneDX 1.6 JSON file per shipped
component, in build/sbom/.

  robot.cdx.json     the robot firmware: the SDK submodules its build uses
                     (named in mise.toml's [env]), the nested submodules
                     `mise run setup` fetches for them, the Arm toolchain
  bridge.cdx.json    the bridge firmware: the submodules
                     firmware/bridge/CMakeLists.txt uses, their nested
                     submodules, the PlatformIO platform (platformio.ini)
  desktop.cdx.json   the desktop calibrator: cyclonedx-gomod's module graph
  handheld.cdx.json  the handheld pak: cyclonedx-gomod's module graph for
                     linux/arm64, gabagool at its pinned release with the
                     local patch as its pedigree, and the device build's base
                     image, Debian packages and Go toolchain (Containerfile)

Every component comes from the repository: submodule commits from
`git submodule status`, versions from the tags at those commits, URLs from
.gitmodules, toolchain versions from mise.toml. Each SBOM records the
checkout's `git describe --always --dirty --abbrev=12`. The run fails if a
component cannot be described, and after writing it checks that every file is
there, is JSON with the expected components, and passes `cyclonedx validate`
against the 1.6 schema.

Run from the repository root (after `mise run handheld-fork`).
"""

import datetime
import json
import os
import re
import shlex
import subprocess
import sys
import tomllib
import uuid
from pathlib import Path

SPEC_VERSION = "1.6"
GIT_DESCRIBE = "spooder:git-describe"
FILES = ("robot", "bridge", "desktop", "handheld")

# The shipped Go programs (main packages, relative to their module).
DESKTOP_MAIN = "cmd/spooder-calibrator"
HANDHELD_MAIN = "cmd/spooder-handheld"

# The mise tools each firmware build uses, with their CycloneDX scope: the
# Arm toolchain's C and C++ runtimes are linked into the robot's image; the
# others only build it. Versions come from mise.toml.
FIRMWARE_TOOLS = {
    "robot": {"gcc-arm-none-eabi": "required", "cmake": "excluded", "ninja": "excluded"},
    "bridge": {"pipx:platformio": "excluded"},
}


class SbomError(Exception):
    pass


# --- Parsing (pure functions, tested by test_sbom.py) ---------------------


def parse_submodule_status(text):
    """`git submodule status --recursive` lines as (state, sha, path); state is
    ' ' (checked out at the recorded commit), '-', '+' or 'U'."""
    rows = []
    for line in text.splitlines():
        if not line.strip():
            continue
        m = re.match(r"^([ +\-U])([0-9a-f]{40}) (\S+)", line)
        if not m:
            raise SbomError(f"unreadable submodule status line: {line!r}")
        rows.append((m.group(1), m.group(2), m.group(3)))
    return rows


def parse_gitmodules(text):
    """`git config -f .gitmodules --list` output as {path: url}."""
    paths, urls = {}, {}
    for line in text.splitlines():
        m = re.match(r"^submodule\.(.+)\.(path|url)=(.*)$", line)
        if m:
            (paths if m.group(2) == "path" else urls)[m.group(1)] = m.group(3)
    missing = sorted(set(paths) - set(urls))
    if missing:
        raise SbomError(f"submodules without a url: {', '.join(missing)}")
    return {paths[name]: urls[name] for name in paths}


def github_repo(url):
    """(owner, repo) of a GitHub https URL."""
    m = re.match(r"^https://github\.com/([\w.-]+)/([\w.-]+?)(?:\.git)?/?$", url)
    if not m:
        raise SbomError(f"not a GitHub repository URL: {url}")
    return m.group(1), m.group(2)


def platform_url(ini_text):
    """The `platform =` URL of platformio.ini."""
    urls = re.findall(r"^\s*platform\s*=\s*(\S+)", ini_text, re.MULTILINE)
    if len(urls) != 1:
        raise SbomError(f"expected one platform in platformio.ini, found {len(urls)}")
    return urls[0]


def github_release(url):
    """(owner, repo, tag) of a GitHub release download URL."""
    m = re.match(r"^https://github\.com/([\w.-]+)/([\w.-]+)/releases/download/([^/]+)/[^/]+$", url)
    if not m:
        raise SbomError(f"not a GitHub release download URL: {url}")
    return m.group(1), m.group(2), m.group(3)


def referenced_submodules(text, prefix_pattern):
    """The external/<name> directories a build file names after a prefix."""
    return sorted(set(re.findall(prefix_pattern + r"/(external/[\w.-]+)", text)))


def setup_nested(commands):
    """The nested submodules `mise run setup` fetches, as {parent: [paths] or
    None (all of the parent's)} from its `git -C <parent> submodule update` lines."""
    nested = {}
    for command in commands:
        words = shlex.split(command)
        if words[:2] != ["git", "-C"] or words[3:5] != ["submodule", "update"]:
            continue
        paths, args = [], iter(words[5:])
        for word in args:
            if word in ("--depth", "--jobs", "--reference"):
                next(args, None)
            elif not word.startswith("-"):
                paths.append(word)
        nested[words[2]] = paths or None
    return nested


def parse_containerfile(text):
    """The device build's pins from its Containerfile."""
    joined = re.sub(r"\\\n", " ", text)
    m = re.search(
        r"^FROM\s+(?:--platform=(\S+)\s+)?([^\s:@]+(?:/[^\s:@]+)*)(?::([^\s@]+))?@(sha256:[0-9a-f]{64})",
        joined,
        re.MULTILINE,
    )
    if not m:
        raise SbomError("Containerfile: no FROM pinned by digest")
    args = dict(re.findall(r"^ARG\s+(\w+)=(\S+)", joined, re.MULTILINE))
    for name in ("SNAPSHOT", "GO_VERSION", "GO_SHA256"):
        if name not in args:
            raise SbomError(f"Containerfile: no ARG {name}")
    install = re.search(r"apt-get install ([^&]*)&&", joined)
    if not install:
        raise SbomError("Containerfile: no apt-get install")
    packages = [w for w in install.group(1).split() if not w.startswith("-")]
    suite = re.search(r"snapshot\.debian\.org/archive/debian/\$\{SNAPSHOT\} (\w+) main", joined)
    go_url = re.search(r'"(https://go\.dev/dl/[^"]+)"', joined)
    cgo = re.search(r"^ENV\s.*\bCGO_ENABLED=(\d)", joined, re.MULTILINE)
    if not (packages and suite and go_url and cgo and m.group(1)):
        raise SbomError("Containerfile: missing the platform, packages, Debian suite, Go URL or CGO_ENABLED")
    goos, goarch = m.group(1).split("/")[:2]
    return {
        "goos": goos,
        "goarch": goarch,
        "cgo": cgo.group(1),
        "image": m.group(2),
        "tag": m.group(3),
        "digest": m.group(4),
        "snapshot": args["SNAPSHOT"],
        "suite": suite.group(1),
        "packages": packages,
        "go_version": args["GO_VERSION"],
        "go_sha256": args["GO_SHA256"],
        "go_url": go_url.group(1).replace("${GO_VERSION}", args["GO_VERSION"]),
    }


def parse_fork_script(text):
    """(module, version, patch path from the repository root) of fork-gabagool.sh."""
    found = {}
    for key in ("module", "version", "patch"):
        m = re.search(rf"^{key}=(\S+)$", text, re.MULTILINE)
        if not m:
            raise SbomError(f"fork-gabagool.sh: no {key}=")
        found[key] = m.group(1)
    if not found["patch"].startswith("$root/"):
        raise SbomError("fork-gabagool.sh: patch is not under $root/")
    return found["module"], found["version"], found["patch"][len("$root/") :]


def mise_tool_version(mise, name):
    value = mise.get("tools", {}).get(name)
    if isinstance(value, dict):
        value = value.get("version")
    if not isinstance(value, str) or not value:
        raise SbomError(f"mise.toml pins no version for {name}")
    return value


def check_bom(doc, refs):
    """Problems with a written SBOM: its shape and the bom-refs it must hold."""
    problems = []
    if doc.get("bomFormat") != "CycloneDX" or doc.get("specVersion") != SPEC_VERSION:
        problems.append(f"not a CycloneDX {SPEC_VERSION} document")
    main = doc.get("metadata", {}).get("component")
    if not main:
        return problems + ["no metadata.component"]
    if not any(p.get("name") == GIT_DESCRIBE and p.get("value") for p in main.get("properties", [])):
        problems.append(f"no {GIT_DESCRIBE} property")
    have = {c.get("bom-ref") for c in doc.get("components", [])}
    if not have:
        problems.append("no components")
    problems += [f"missing component {r}" for r in sorted(set(refs) - have)]
    return problems


# --- Building -------------------------------------------------------------


def run(args, cwd=None, env=None):
    result = subprocess.run(args, cwd=cwd, env=env, capture_output=True, text=True)
    if result.returncode != 0:
        raise SbomError(f"{' '.join(args)} failed:\n{result.stderr.strip()}")
    return result.stdout


def prop(name, value):
    return {"name": name, "value": value}


def new_bom(main, describe):
    main.setdefault("properties", []).append(prop(GIT_DESCRIBE, describe))
    return {
        "bomFormat": "CycloneDX",
        "specVersion": SPEC_VERSION,
        "serialNumber": f"urn:uuid:{uuid.uuid4()}",
        "version": 1,
        "metadata": {
            "timestamp": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
            "tools": {"components": [{"type": "application", "name": "spooder tools/sbom.py"}]},
            "component": main,
        },
        "components": [],
        "dependencies": [],
    }


class Repo:
    def __init__(self, root):
        self.root = root
        self.status = {path: (state, sha) for state, sha, path in parse_submodule_status(
            run(["git", "submodule", "status", "--recursive"], cwd=root))}
        self.top = parse_gitmodules(run(["git", "config", "-f", ".gitmodules", "--list"], cwd=root))
        self.mise = tomllib.loads((root / "mise.toml").read_text())
        self.describe = run(["git", "describe", "--always", "--dirty", "--abbrev=12"], cwd=root).strip()

    def gitmodules_of(self, parent):
        text = run(["git", "config", "-f", ".gitmodules", "--list"], cwd=self.root / parent)
        return {f"{parent}/{path}": url for path, url in parse_gitmodules(text).items()}

    def submodule(self, path, url):
        """A component for a checked-out submodule at its recorded commit."""
        state, sha = self.status.get(path, ("?", ""))
        if state != " ":
            why = {"-": "is not checked out (mise run setup)", "+": "is not at its recorded commit",
                   "U": "has merge conflicts", "?": "is not a submodule"}[state]
            raise SbomError(f"{path} {why}")
        tags = sorted(run(["git", "-C", path, "tag", "--points-at", sha], cwd=self.root).split())
        version = tags[0] if tags else sha
        owner, repo = github_repo(url)
        props = [prop("spooder:git-commit", sha), prop("spooder:submodule-path", path)]
        if len(tags) > 1:
            props.append(prop("spooder:git-tags", " ".join(tags)))
        return {
            "type": "library",
            "bom-ref": f"submodule:{path}",
            "name": repo,
            "version": version,
            "purl": f"pkg:github/{owner}/{repo}@{version}",
            "externalReferences": [{"type": "vcs", "url": url}],
            "properties": props,
        }

    def firmware_bom(self, name, title, submodules):
        main = {"type": "firmware", "bom-ref": f"spooder-{name}", "name": title, "version": self.describe}
        bom = new_bom(main, self.describe)
        nested_setup = setup_nested(self.mise["tasks"]["setup"]["run"])
        top_refs = []
        for path in submodules:
            component = self.submodule(path, self.top[path])
            bom["components"].append(component)
            top_refs.append(component["bom-ref"])
            children = []
            if path in nested_setup:
                available = self.gitmodules_of(path)
                wanted = nested_setup[path]
                if wanted is None:
                    wanted = sorted(p[len(path) + 1 :] for p in available)
                for child in wanted:
                    child_path = f"{path}/{child}"
                    if child_path not in available:
                        raise SbomError(f"mise run setup fetches {child_path}, which {path}/.gitmodules lacks")
                    nested = self.submodule(child_path, available[child_path])
                    bom["components"].append(nested)
                    children.append(nested["bom-ref"])
                    bom["dependencies"].append({"ref": nested["bom-ref"], "dependsOn": []})
            bom["dependencies"].append({"ref": component["bom-ref"], "dependsOn": children})
        for tool, scope in FIRMWARE_TOOLS[name].items():
            version = mise_tool_version(self.mise, tool)
            bare = tool.split(":", 1)[-1]
            bom["components"].append({
                "type": "application",
                "bom-ref": f"mise:{tool}",
                "name": bare,
                "version": version,
                "scope": scope,
                "purl": f"pkg:generic/{bare}@{version}",
                "properties": [prop("spooder:role", "toolchain"), prop("spooder:pinned-by", "mise.toml")],
            })
            top_refs.append(f"mise:{tool}")
            bom["dependencies"].append({"ref": f"mise:{tool}", "dependsOn": []})
        bom["dependencies"].insert(0, {"ref": main["bom-ref"], "dependsOn": top_refs})
        return bom

    def assign_submodules(self):
        """Each top-level submodule to the firmware whose build names it."""
        robot = referenced_submodules(json.dumps(self.mise.get("env", {})), r"\{\{config_root\}\}")
        bridge = referenced_submodules((self.root / "firmware/bridge/CMakeLists.txt").read_text(), r"\$\{SPOODER_ROOT\}")
        claimed = robot + bridge
        unclaimed = sorted(set(self.top) - set(claimed))
        twice = sorted({p for p in claimed if claimed.count(p) > 1})
        unknown = sorted(set(claimed) - set(self.top))
        if unclaimed or twice or unknown:
            raise SbomError(f"submodules not assigned to exactly one firmware: unclaimed {unclaimed}, "
                            f"claimed twice {twice}, not submodules {unknown}")
        return robot, bridge


def go_bom(repo, module_dir, main_pkg, env):
    if not (repo.root / module_dir / main_pkg).is_dir():
        raise SbomError(f"{module_dir}/{main_pkg} does not exist")
    out = run(["cyclonedx-gomod", "app", "-json", "-std", "-licenses", "-output-version", SPEC_VERSION,
               "-main", main_pkg, module_dir], cwd=repo.root, env={**os.environ, **env})
    bom = json.loads(out)
    bom["metadata"]["component"].setdefault("properties", []).append(prop(GIT_DESCRIBE, repo.describe))
    return bom


def replace_ref(bom, old, new):
    for dep in bom.get("dependencies", []):
        if dep.get("ref") == old:
            dep["ref"] = new
        dep["dependsOn"] = [new if r == old else r for r in dep.get("dependsOn", [])]


def apply_fork(repo, bom):
    """gabagool at its pinned release, with the local patch as its pedigree:
    cyclonedx-gomod gives a local replacement the checkout's pseudo-version."""
    module, version, patch = parse_fork_script((repo.root / "desktop/handheld/scripts/fork-gabagool.sh").read_text())
    listed = json.loads(run(["go", "list", "-m", "-json", module], cwd=repo.root / "desktop/handheld"))
    if listed.get("Version") != version or not listed.get("Replace"):
        raise SbomError(f"desktop/handheld requires {module} {listed.get('Version')}, "
                        f"not the fork script's {version} by a local replacement")
    matches = [c for c in bom["components"] if c.get("name") == module]
    if len(matches) != 1:
        raise SbomError(f"cyclonedx-gomod listed {len(matches)} components for {module}")
    component = matches[0]
    old_version, old_ref = component["version"], component["bom-ref"]
    component["version"] = version
    component["purl"] = component["purl"].replace(f"@{old_version}", f"@{version}")
    component["bom-ref"] = old_ref.replace(f"@{old_version}", f"@{version}")
    component.pop("hashes", None)  # of the patched local copy, not the release
    patch_text = (repo.root / patch).read_text()
    component["pedigree"] = {
        "patches": [{"type": "unofficial", "diff": {"text": {"content": patch_text}, "url": patch}}],
        "notes": f"Built from the patched copy made by desktop/handheld/scripts/fork-gabagool.sh ({patch}).",
    }
    replace_ref(bom, old_ref, component["bom-ref"])
    return component["bom-ref"]


def device_build_components(pins):
    """The handheld's device build environment: the base image, the Debian
    packages from the snapshot and the Go toolchain (build-time, so excluded)."""
    image_name = pins["image"].rsplit("/", 1)[-1]
    qualifiers = f"arch={pins['goarch']}&repository_url={pins['image']}"
    if pins["tag"]:
        qualifiers += f"&tag={pins['tag']}"
    components = [{
        "type": "container",
        "bom-ref": "device-build:image",
        "name": pins["image"],
        "version": pins["digest"],
        "scope": "excluded",
        "purl": f"pkg:oci/{image_name}@{pins['digest'].replace(':', '%3A')}?{qualifiers}",
        "properties": [prop("spooder:role", "device-build-image"),
                       prop("spooder:pinned-by", "desktop/handheld/build/Containerfile")],
    }]
    for package in pins["packages"]:
        components.append({
            "type": "library",
            "bom-ref": f"device-build:deb:{package}",
            "name": package,
            "scope": "excluded",
            "purl": f"pkg:deb/debian/{package}?arch={pins['goarch']}&distro={pins['suite']}",
            "properties": [prop("spooder:role", "device-build-package"),
                           prop("spooder:debian-snapshot", pins["snapshot"])],
        })
    components.append({
        "type": "application",
        "bom-ref": "device-build:go",
        "name": "go",
        "version": pins["go_version"],
        "scope": "excluded",
        "hashes": [{"alg": "SHA-256", "content": pins["go_sha256"]}],
        "purl": f"pkg:generic/go@{pins['go_version']}?download_url={pins['go_url']}",
        "externalReferences": [{"type": "distribution", "url": pins["go_url"]}],
        "properties": [prop("spooder:role", "device-build-toolchain")],
    })
    return components


def build_all(repo):
    """{name: (bom, bom-refs it must hold)}."""
    robot_subs, bridge_subs = repo.assign_submodules()
    boms = {}

    robot = repo.firmware_bom("robot", "spooder-robot-firmware", robot_subs)
    boms["robot"] = robot

    bridge = repo.firmware_bom("bridge", "spooder-bridge-firmware", bridge_subs)
    url = platform_url((repo.root / "firmware/bridge/platformio.ini").read_text())
    owner, name, tag = github_release(url)
    bridge["components"].append({
        "type": "framework",
        "bom-ref": "platformio:platform",
        "name": name,
        "version": tag,
        "purl": f"pkg:github/{owner}/{name}@{tag}",
        "externalReferences": [{"type": "distribution", "url": url},
                               {"type": "vcs", "url": f"https://github.com/{owner}/{name}"}],
        "properties": [prop("spooder:pinned-by", "firmware/bridge/platformio.ini")],
    })
    bridge["dependencies"][0]["dependsOn"].append("platformio:platform")
    bridge["dependencies"].append({"ref": "platformio:platform", "dependsOn": []})
    boms["bridge"] = bridge

    desktop_env = repo.mise["tasks"]["desktop-build"].get("env", {})
    boms["desktop"] = go_bom(repo, "desktop", DESKTOP_MAIN, {"CGO_ENABLED": str(desktop_env.get("CGO_ENABLED", "0"))})

    pins = parse_containerfile((repo.root / "desktop/handheld/build/Containerfile").read_text())
    handheld = go_bom(repo, "desktop/handheld", HANDHELD_MAIN,
                      {"GOOS": pins["goos"], "GOARCH": pins["goarch"], "CGO_ENABLED": pins["cgo"]})
    fork_ref = apply_fork(repo, handheld)
    extra = device_build_components(pins)
    handheld["components"] += extra
    handheld.setdefault("dependencies", []).extend({"ref": c["bom-ref"], "dependsOn": []} for c in extra)
    boms["handheld"] = handheld

    expected = {}
    for key, bom in boms.items():
        refs = {c["bom-ref"] for c in bom["components"]}
        if key in ("desktop", "handheld"):
            std = [c["bom-ref"] for c in bom["components"] if c.get("name") == "std"]
            if not std:
                raise SbomError(f"{key}: cyclonedx-gomod listed no standard library")
        expected[key] = refs
    expected["handheld"].add(fork_ref)
    return boms, expected


def verify(out_dir, expected):
    """Every file there, JSON, holding its components, valid against the schema."""
    failures = []
    for key in FILES:
        path = out_dir / f"{key}.cdx.json"
        try:
            doc = json.loads(path.read_text())
        except (OSError, json.JSONDecodeError) as error:
            failures.append(f"{path}: {error}")
            continue
        failures += [f"{path}: {p}" for p in check_bom(doc, expected[key])]
        result = subprocess.run(["cyclonedx", "validate", "--input-file", str(path), "--input-format", "json",
                                 "--input-version", "v" + SPEC_VERSION.replace(".", "_"), "--fail-on-errors"],
                                capture_output=True, text=True)
        if result.returncode != 0:
            failures.append(f"{path}: cyclonedx validate failed:\n{result.stdout}{result.stderr}")
    return failures


def main():
    root = Path(run(["git", "rev-parse", "--show-toplevel"]).strip())
    out_dir = root / "build/sbom"
    try:
        repo = Repo(root)
        boms, expected = build_all(repo)
    except SbomError as error:
        print(f"sbom: {error}", file=sys.stderr)
        return 1
    out_dir.mkdir(parents=True, exist_ok=True)
    for stale in out_dir.glob("*.cdx.json"):
        stale.unlink()
    for key in FILES:
        (out_dir / f"{key}.cdx.json").write_text(json.dumps(boms[key], indent=2) + "\n")
    failures = verify(out_dir, expected)
    if failures:
        print("sbom: the written SBOMs failed their checks:", file=sys.stderr)
        for failure in failures:
            print(f"  {failure}", file=sys.stderr)
        return 1
    print(f"sbom: {repo.describe}")
    for key in FILES:
        print(f"  build/sbom/{key}.cdx.json  {len(boms[key]['components'])} components")
    return 0


if __name__ == "__main__":
    sys.exit(main())
