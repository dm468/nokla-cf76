#!/bin/sh
# Build the El71 api-daemon remote service (child daemon + JS client) into tools/el71-svc/dist/.
# Same approach as services/Sideload|Screencapture of the jailbreak (gogogoghost/nokia-2780-flip-jailbreak-tutorial):
# built inside the api-daemon source tree of the firmware era (commit 05fadcb, KaiOS 3.1 / daemon 3.1.0), Rust 1.62,
# NDK r21e, target armv7-linux-androideabi.  Toolchains live in $CACHE (default ~/.cache/el71n-svc, ~5 GB):
#   rustup (RUSTUP_HOME/CARGO_HOME there), android-ndk-r21e, api-daemon-05fadcb.../ (codeload tarball, no git).
# Setup once (see README-phone.md "Запуск с иконки"):  CACHE=... tools/el71-svc/build.sh setup
set -e
S=$(cd "$(dirname "$0")" && pwd)
CACHE=${CACHE:-$HOME/.cache/el71n-svc}
COMMIT=05fadcb8093e1873ea7d1c0013711ede69d0740b
AD=$CACHE/api-daemon-$COMMIT
NDK=$CACHE/android-ndk-r21e
TC=$NDK/toolchains/llvm/prebuilt/linux-x86_64
export RUSTUP_HOME=$CACHE/rustup CARGO_HOME=$CACHE/cargo
if [ "${1:-}" = setup ]; then
    mkdir -p "$CACHE"; cd "$CACHE"
    [ -d "$AD" ] || { curl -sL https://codeload.github.com/kaiostech/api-daemon/tar.gz/$COMMIT | tar xz; }
    [ -x "$TC/bin/armv7a-linux-androideabi29-clang" ] || {
        curl -sL -o ndk.zip https://dl.google.com/android/repository/android-ndk-r21e-linux-x86_64.zip
        unzip -q -o ndk.zip 'android-ndk-r21e/toolchains/llvm/*' 'android-ndk-r21e/sysroot/*' 'android-ndk-r21e/platforms/*' \
            'android-ndk-r21e/source.properties' 'android-ndk-r21e/meta/*' 'android-ndk-r21e/build/*' 'android-ndk-r21e/toolchains/arm-linux-androideabi-4.9/*'
        rm -f ndk.zip; }
    [ -x "$CARGO_HOME/bin/cargo" ] || { curl -sSf https://sh.rustup.rs | sh -s -- -y --no-modify-path --profile minimal --default-toolchain 1.62.0; }
    "$CARGO_HOME/bin/rustup" target add armv7-linux-androideabi --toolchain 1.62.0
    [ -d "$S/client/node_modules" ] || (cd "$S/client" && npm install --no-audit --no-fund)
    exit 0
fi
[ -d "$AD" ] && [ -x "$TC/bin/armv7a-linux-androideabi29-clang" ] && [ -x "$CARGO_HOME/bin/cargo" ] ||
    { echo "toolchain missing: run $0 setup" >&2; exit 1; }
# host libselinux link-only stub (common links -lselinux also for the host build scripts)
HL=$CACHE/host-libs
if [ ! -f "$HL/libselinux.so" ]; then
    mkdir -p "$HL"; printf 'int security_getenforce(void) { return -1; }\n' > "$HL/s.c"
    ${CC:-cc} -shared -fPIC -o "$HL/libselinux.so" "$HL/s.c"
fi
export LIBRARY_PATH="$HL${LIBRARY_PATH:+:$LIBRARY_PATH}" LD_LIBRARY_PATH="$HL${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
rm -rf "$AD/services/El71" "$AD/child-El71-daemon"
mkdir -p "$AD/services/El71" "$AD/child-El71-daemon"
cp -r "$S/Cargo.toml" "$S/build.rs" "$S/src" "$AD/services/El71/"
cp -r "$S/daemon/Cargo.toml" "$S/daemon/src" "$AD/child-El71-daemon/"
grep -q '"services/El71"' "$AD/Cargo.toml" ||
    sed -i 's#^members = \[#members = [\n  "services/El71",\n  "child-El71-daemon",#' "$AD/Cargo.toml"
grep -q armv7-linux-androideabi "$AD/.cargo/config" || cat >> "$AD/.cargo/config" <<CFG

[build]
target = "armv7-linux-androideabi"

[target.armv7-linux-androideabi]
linker = "$TC/bin/armv7a-linux-androideabi29-clang"
rustflags = ["-C", "opt-level=z"]
CFG
(cd "$AD" && BUILD_WITH_NDK_DIR=$NDK CC_armv7_linux_androideabi=$TC/bin/armv7a-linux-androideabi29-clang \
    AR_armv7_linux_androideabi=$TC/bin/llvm-ar "$CARGO_HOME/bin/cargo" +1.62.0 build -j4 --release -p el71-daemon)
mkdir -p "$S/dist"
cp "$AD/target/armv7-linux-androideabi/release/el71-daemon" "$S/dist/daemon"
"$TC/bin/llvm-strip" "$S/dist/daemon"
# JS client: codegen output generated/el71_service.js (written by build.rs next to the service sources)
GEN=$(ls "$AD"/services/El71/generated/el71_service.js 2>/dev/null || find "$AD/services/El71" -name 'el71_service.js' | head -1)
[ -f "$GEN" ] || { echo "generated JS client not found" >&2; exit 1; }
[ -d "$S/client/node_modules" ] || (cd "$S/client" && npm install --no-audit --no-fund)
(cd "$S/client" && EL71_CLIENT_ENTRY="$GEN" EL71_CLIENT_OUT="$S/dist/el71_service.js" node build.mjs)
ls -la "$S/dist"
