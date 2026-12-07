#!/bin/sh
# Build siepatcher's chaosloader with the el71-native "-emulator" fix (emulator-boot.patch) into ../../bin/chaosloader
# (used by tools/el71-flash.sh siepatcher ...).  siepatcher itself is NOT part of this repository (its upstream has no
# license file); this script fetches it:
#   https://github.com/siemens-mobile-hacks/siepatcher  (tested at commit 4df088a01f2328e26629139509b5be3f8fc8882c)
#   https://github.com/kibab/goserial                    (go.mod: replace => ../goserial; tested at 5220473)
# Needs git and Go >= 1.19.  Env WORK (default ./work next to this script).
set -e
D=$(cd "$(dirname "$0")" && pwd)
WORK=${WORK:-$D/work}
mkdir -p "$WORK"; cd "$WORK"
[ -d siepatcher ] || { git clone -q https://github.com/siemens-mobile-hacks/siepatcher.git
                      git -C siepatcher checkout -q 4df088a01f2328e26629139509b5be3f8fc8882c; }
[ -d goserial ] || { git clone -q https://github.com/kibab/goserial.git
                    git -C goserial checkout -q 522047380c058b89b45c291588ffd155945cc452; }
cd siepatcher
git apply --check "$D/emulator-boot.patch" 2>/dev/null && git apply "$D/emulator-boot.patch"
mkdir -p "$D/../../bin"
go build -o "$D/../../bin/chaosloader" ./cmd/chaosloader
echo "built $(cd "$D/../../bin" && pwd)/chaosloader"
