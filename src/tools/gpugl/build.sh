#!/bin/sh
# Build the GPU helper (gpugl) and the feasibility probe (gltest) for the Nokia 2780 (armv7a android 29, NDK r21e
# as el71-native tools/camgrab).
set -e
D=$(cd "$(dirname "$0")" && pwd)
NDK=${NDK:-$HOME/.cache/el71n-svc/android-ndk-r21e}
CC=$NDK/toolchains/llvm/prebuilt/linux-x86_64/bin/armv7a-linux-androideabi29-clang
$CC -O2 -Wall -o "$D/gltest" "$D/gltest.c" -lEGL -lGLESv1_CM -lm
$CC -O2 -Wall -mfpu=neon -o "$D/gpugl" "$D/gpugl.c" "$D/gpu_replay.c" "$D/gpu_egl.c" "$D/gpu_replay2.c" -lEGL -lGLESv1_CM -lGLESv2 -lm
echo "built $D/gltest $D/gpugl"
