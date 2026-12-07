#!/bin/sh
# mkemu.sh FULL.bin [OUT.bin] — the base image for tools/mkimage.py: an EL71 sw45 full flash dump (64 MB, read with
# V_Klay/siepatcher from a real EL71) + emu-patches.vkp (GSM layer-1 timing checks that fire without a radio).
# Default OUT: fw/el71-emu.bin (= mkimage --base).
set -e
D=$(cd "$(dirname "$0")" && pwd)
python3 "$D/vkp.py" "$1" "$D/emu-patches.vkp" "${2:-$D/el71-emu.bin}"
