#!/usr/bin/env bash
# The pinned MitCad: fetch its AppImage (or take MITCAD), check it and print
# its path. Every mise task that runs MitCad calls this first.
#
#   tools/mitcad.sh                     # fetch into build/tools/ if missing, check, print the path
#   MITCAD=/path/to/AppImage tools/mitcad.sh   # check that copy instead, print its path
#
# Fails, naming what it found and what it needs, when the file's SHA-256 or
# `cli --version` differs from the pin. A newer MitCad is a reviewed pin
# change: the version, the URL and the checksum together, after reading its
# changelog (CLAUDE.md, "Dependencies are pinned").
set -euo pipefail

VERSION=0.77.0
URL="https://github.com/mitcad/Mitcad/releases/download/v${VERSION}/Mitcad-${VERSION}-x86_64.AppImage"
SHA256=086464a484ec87c5a4b5d31fc31b36765fc18183c7c3a24979f4fde55d27c9f5

root=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)

fail() {
  echo "mitcad.sh: $*" >&2
  exit 1
}

check_sum() {
  local have
  have=$(sha256sum "$1" | cut -d' ' -f1)
  [[ $have == "$SHA256" ]] || fail "$1 has SHA-256 $have, MitCad $VERSION's is $SHA256"
}

check_version() {
  local have
  have=$("$1" cli --version 2>/dev/null | head -n1) || true
  [[ $have == "mitcad-cli $VERSION" ]] || fail "$1 is ${have:-not a MitCad that runs}, the pin is mitcad-cli $VERSION"
}

if [[ -n ${MITCAD:-} ]]; then
  [[ -f $MITCAD ]] || fail "MITCAD=$MITCAD is not a file"
  # The person's own copy: its version first, so another release is named
  # as such, then the checksum.
  [[ -x $MITCAD ]] || fail "MITCAD=$MITCAD is not executable"
  check_version "$MITCAD"
  check_sum "$MITCAD"
  echo "$MITCAD"
  exit 0
fi

appimage="$root/build/tools/Mitcad-${VERSION}-x86_64.AppImage"
if [[ ! -f $appimage ]]; then
  mkdir -p "$(dirname "$appimage")"
  echo "mitcad.sh: fetching $URL" >&2
  curl --fail --location --silent --show-error --output "$appimage.part" "$URL"
  mv "$appimage.part" "$appimage"
fi
# A download is never run before its checksum matches.
check_sum "$appimage"
chmod +x "$appimage"
check_version "$appimage"
echo "$appimage"
