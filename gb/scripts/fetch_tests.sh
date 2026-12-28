#!/usr/bin/env bash
# Fetches the free (MIT licensed) test suites used by dv/test_gb.py into dv/ext/ (not committed).
#   SingleStepTests/sm83   CPU tests, one JSON file per opcode (~160 MB)
#   mooneye-test-suite     timing/hardware tests; built here with WLA-DX (wla-gb, wlalink on PATH)
#   dmg-acid2              picture-unit test: the release .gb and the reference picture
# No commercial games and no boot ROM: the console starts in the post-boot state instead.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); EXT=${GB_EXT:-$HERE/../dv/ext}; mkdir -p "$EXT"; cd "$EXT"
clone() {   # url dir commit
    [ -d "$2" ] || git clone --filter=blob:none -q "$1" "$2"
    git -C "$2" checkout -q "$3"
}
clone https://github.com/SingleStepTests/sm83.git sm83 f9c30210245dd691661db39f5ace022c465ecc2f
clone https://github.com/Gekkio/mooneye-test-suite.git mooneye-test-suite 31510e12eea6286d36eea060a6adde755e1067aa
clone https://github.com/mattcurrie/dmg-acid2.git dmg-acid2 8a98ce731f96dde032ffb22ec36dc985d78fdb18
[ -f dmg-acid2.gb ] || curl -sSL -o dmg-acid2.gb \
    https://github.com/mattcurrie/dmg-acid2/releases/download/v1.0/dmg-acid2.gb
if command -v wla-gb > /dev/null; then
    make -C mooneye-test-suite -s -j"$(nproc)" > /dev/null
else
    echo "wla-gb not found: mooneye tests will be skipped (build WLA-DX, https://github.com/vhelin/wla-dx)"
fi
echo "test suites in $EXT"
