#!/bin/sh
# netfw-build.sh: rebuild netfw (bt-pan-fw copy over the runner host network, netfw/), copy its VKP to
# patches/netfw_EL71v45.vkp (listed in patches/vkp.list), rebuild the image (tools/mkimage.py) and check it.
set -e
ROOT=$(cd "$(dirname "$0")/.." && pwd)
# LOG=1: debug build (PLOG lines -> runner log "netfw")
if [ -n "${LOG:-}" ]; then make -C "$ROOT/netfw" -s log; V=EL71v45-log; else make -C "$ROOT/netfw" -s; V=EL71v45; fi
cp "$ROOT/netfw/build/$V/bt-pan-fw_EL71v45.vkp" "$ROOT/patches/netfw_EL71v45.vkp"
python3 "$ROOT/tools/mkimage.py" | grep -E 'vkp |RESULT'
python3 "$ROOT/tools/patches_check.py" | tail -1
