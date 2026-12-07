#!/bin/sh
# Build camgrab for the Nokia 2780 (armv7a android 29) with the NDK used for el71-svc.
set -e
D=$(cd "$(dirname "$0")" && pwd)
NDK=${NDK:-$HOME/.cache/el71n-svc/android-ndk-r21e}
CC=$NDK/toolchains/llvm/prebuilt/linux-x86_64/bin/armv7a-linux-androideabi29-clang
$CC -O2 -Wall -o "$D/camgrab" "$D/camgrab.c" -lcamera2ndk -lmediandk -landroid -lbinder_ndk -llog -ldl
echo "built $D/camgrab"
