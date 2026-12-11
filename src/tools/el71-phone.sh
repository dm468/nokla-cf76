#!/bin/sh
# el71-phone.sh install | start [HOURS] | stop | status | app-start | uninstall — EL71 mode on the Nokia 2780 Flip
# from the PC (M2-L; README-phone.md).  Phone side: /data/local/el71n/el71.sh (survives reboots, unlike /data/local/tmp).
#   install    push runner + scripts + image (only if md5 differs) to /data/local/el71n, install the api-daemon remote
#              service El71 (/data/local/service/api-daemon/remote/El71/daemon + line El71=3 in remote_services.toml,
#              backup .orig; build: tools/el71-svc/build.sh) and the KaiOS app "EL71" (appscmd) that calls it.
#              The service is registered when api-daemon starts: after the first install reboot the phone (or
#              'install' asks you to; RESTART_API=1 restarts api-daemon right away = KaiOS restarts).  The old
#              el71d helper + updater-daemon boot hook (previous version) are removed.
#              Run again after a rebuild (refused while EL71 runs).  The flash working copy user.work is kept.
#              Env IMGDIR / RUNNER / HLETSV: a tested mkimage --out-dir, frozen runner and the hle.tsv it was built with.
#   start [H]  el71.sh start H (default: no session limit): KaiOS stops, EL71 on the screen with the Nokia keys.
#   stop       el71.sh stop (detached: KaiOS restart drops USB adb for 5-30 s), waits until b2g runs.
#   status     el71.sh status.
#   uninstall  remove the app, the El71 service (remote_services.toml line + remote/El71), the old boot hook/el71d
#              if any, and /data/local/el71n (incl. EL71 settings user.work!).
# Env: ADB_SERIAL (default: the first adb device), ADB_WIFI (IP:5555, also tried).
# The image + .esn contain the user's IMEI/ESN: they go only to the user's own phone.
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
P=/data/local/el71n
SVC=/data/local/service/api-daemon
pick() {
    for S in ${ADB_SERIAL:-$(adb devices 2>/dev/null | awk 'NR>1 && $2=="device" {print $1; exit}')} ${ADB_WIFI:-}; do
        case $S in *:*) adb connect $S >/dev/null 2>&1 ;; esac
        [ "$(adb -s $S get-state 2>/dev/null)" = device ] && { A="adb -s $S"; return 0; }
    done
    return 1
}
pick || { echo "el71-phone: phone not reachable over adb" >&2; exit 1; }
wait_kaios() {   # wait (<= 120 s, USB may drop) until b2g runs and the LOG on the phone has PATTERN
    T0=$(date +%s)
    while [ $(($(date +%s) - T0)) -lt 120 ]; do
        sleep 5
        pick || continue
        if $A shell "grep -q '$2' $1 2>/dev/null" && [ "$($A shell getprop init.svc.b2g | tr -d '\r')" = running ]; then
            return 0
        fi
    done
    return 1
}
case "${1:-}" in
install)
    if $A shell "pgrep -f [e]l71n/el71run >/dev/null"; then echo "el71-phone: EL71 mode is running, stop it first" >&2; exit 1; fi
    for f in runner/el71run tools/el71-svc/dist/daemon tools/el71-svc/dist/el71_service.js build/el71-native.bin build/patches.bin patches/hle.tsv; do
        [ -f "$ROOT/$f" ] || { echo "el71-phone: $ROOT/$f missing (make -C runner; tools/mkimage.py)" >&2; exit 1; }
    done
    IMGDIR=${IMGDIR:-$ROOT/build}           # env IMGDIR / RUNNER: install a tested mkimage --out-dir / frozen runner
    RUNNER=${RUNNER:-$ROOT/runner/el71run}
    IMG=$IMGDIR/el71-native.bin
    ESN=$ROOT/../fwsrc/emu/el71-23oct-noelfpack.bin.esn
    [ -f "$IMG.esn" ] && ESN=$IMG.esn
    $A shell "mkdir -p $P/img $P/out" || exit 1
    L=$(md5sum < "$IMG" | cut -c1-32)
    R=$($A shell "md5sum $P/img/el71-native.bin 2>/dev/null" | cut -c1-32)
    if [ "$L" != "$R" ]; then
        # same image already in the test directory: copy on the phone instead of 64 MB over adb
        R2=$($A shell "md5sum /data/local/tmp/el71n/img/el71-native.bin 2>/dev/null" | cut -c1-32)
        if [ "$L" = "$R2" ]; then $A shell "cp /data/local/tmp/el71n/img/el71-native.bin $P/img/el71-native.bin" || exit 1
        else echo "el71-phone: pushing image (64 MB)"; $A push "$IMG" $P/img/el71-native.bin >/dev/null || exit 1; fi
    fi
    $A push "$IMGDIR/patches.bin" $P/img/patches.bin >/dev/null &&
    $A push "$ESN" $P/img/el71-native.bin.esn >/dev/null &&
    $A push "$RUNNER" $P/el71run >/dev/null &&
    $A push "${HLETSV:-$ROOT/patches/hle.tsv}" $P/hle.tsv >/dev/null &&   # HLETSV: the hle.tsv IMGDIR was built with
    $A push "$ROOT/tools/phone/runh.sh" $P/runh.sh >/dev/null &&
    $A push "$ROOT/tools/phone/wd.sh" $P/wd.sh >/dev/null &&
    $A push "$ROOT/tools/phone/snd.sh" $P/snd.sh >/dev/null &&
    $A push "$ROOT/tools/phone/sd.sh" $P/sd.sh >/dev/null &&
    $A push "$ROOT/tools/phone/el71.sh" $P/el71.sh >/dev/null &&
    $A push "$ROOT/tools/phone/patches.sh" $P/patches.sh >/dev/null || exit 1
    # function names for the crash screen (runner crash.c; tools/mksyms.py), next to hle.tsv; optional
    [ -f "$ROOT/patches/syms.tsv" ] && { $A push "$ROOT/patches/syms.tsv" $P/syms.tsv >/dev/null || exit 1; }
    # firmware patches from the app (runner rtpatch.c): HLE'd function bodies of this image, CA bundle for curl
    NR=$(mktemp) && python3 "$ROOT/tools/rtp-native.py" "${HLETSV:-$ROOT/patches/hle.tsv}" "$NR" &&
        $A push "$NR" $P/img/native-ranges.tsv >/dev/null; rm -f "$NR"
    $A shell "mkdir -p $P/patches/vkp"
    [ -f /etc/ssl/certs/ca-certificates.crt ] && $A push /etc/ssl/certs/ca-certificates.crt $P/patches/cacert.pem >/dev/null
    # camera: Nokia camera frames for the EL71 camera (runner dev/camera.c starts $P/camgrab while the EL71 camera runs)
    if [ -f "$ROOT/tools/camgrab/camgrab" ]; then $A push "$ROOT/tools/camgrab/camgrab" $P/camgrab >/dev/null && $A shell "chmod 755 $P/camgrab" || exit 1; fi
    # General MIDI SoundFont for the runner's host MIDI synthesizer (dev/midi_synth.c; 5.7 MB, pushed when it differs)
    SF2=$ROOT/runner/third_party/soundfont/TimGM6mb.sf2
    if [ -f "$SF2" ] && [ "$(md5sum < "$SF2" | cut -c1-32)" != "$($A shell "md5sum $P/TimGM6mb.sf2 2>/dev/null" | cut -c1-32)" ]; then
        $A push "$SF2" $P/TimGM6mb.sf2 >/dev/null || exit 1
    fi
    # sound is always on and the microphone on by default (user 2026-12-07: no switches): old flag files go
    $A shell "rm -f $P/NO_SOUND $P/NO_MIC /data/local/tmp/el71n/NO_SOUND"
    $A shell "chmod 755 $P/el71run $P/runh.sh $P/wd.sh $P/sd.sh $P/el71.sh $P/patches.sh; chmod 700 $P" || exit 1
    # migrate the working copy of the earlier M2-T6 draft (if any)
    $A shell "[ -f $P/user.work ] || [ ! -f /data/local/tmp/el71n/img/user.work ] || { cp /data/local/tmp/el71n/img/user.work $P/user.work; cp /data/local/tmp/el71n/img/user.work.meta $P/user.work.meta 2>/dev/null; cp /data/local/tmp/el71n/img/user.work.efa $P/user.work.efa 2>/dev/null; echo 'el71-phone: user.work taken over from /data/local/tmp/el71n/img'; }"
    # api-daemon remote service El71 (root api-daemon spawns it for the app; it runs el71.sh via su)
    $A push "$ROOT/tools/el71-svc/dist/daemon" /data/local/tmp/el71-svc-daemon >/dev/null || exit 1
    NEW=$($A shell "R=$SVC; [ -f \$R/remote_services.toml.orig ] || cp -p \$R/remote_services.toml \$R/remote_services.toml.orig
      mkdir -p \$R/remote/El71; cmp -s /data/local/tmp/el71-svc-daemon \$R/remote/El71/daemon && N=0 || N=1
      mv -f /data/local/tmp/el71-svc-daemon \$R/remote/El71/daemon; chmod 755 \$R/remote/El71 \$R/remote/El71/daemon
      chown -R 10003:10003 \$R/remote/El71; chcon u:object_r:system_data_file:s0 \$R/remote/El71/daemon 2>/dev/null
      grep -q '^El71=' \$R/remote_services.toml || { echo El71=3 >> \$R/remote_services.toml; N=1; }; echo \$N" | tr -d '\r')
    # the previous version used a helper daemon el71d started by a hook in updater-daemon: remove it
    $A shell "[ -f $P/el71.sh ] && sh $P/el71.sh hook-off >/dev/null; pkill -x el71d; rm -f $P/el71d $P/token $P/el71d.log"
    TMP=$(mktemp -d)
    cp "$ROOT"/tools/kaios-app/* "$ROOT/tools/el71-svc/dist/el71_service.js" "$TMP"/
    (cd "$TMP" && zip -q -X -r application.zip manifest.webmanifest index.html app.js patches.js el71_service.js icon56.png icon112.png) || exit 1
    $A push "$TMP/application.zip" /data/local/tmp/el71-app.zip >/dev/null || exit 1
    rm -rf "$TMP"
    echo "el71-phone: installing the KaiOS app"
    $A shell "appscmd install /data/local/tmp/el71-app.zip; rm -f /data/local/tmp/el71-app.zip"
    if [ "$NEW" = 1 ]; then
        if [ "${RESTART_API:-0}" = 1 ]; then
            echo "el71-phone: restarting api-daemon (KaiOS restarts)"; $A shell "stop api-daemon; start api-daemon"
        else
            echo "el71-phone: service El71 new/changed: REBOOT the phone once (adb reboot) or rerun with RESTART_API=1"
        fi
    fi
    $A shell "sh $P/el71.sh status"
    ;;
start)
    $A shell "sh $P/el71.sh start ${2:-}"
    ;;
stop)
    $A shell "pgrep -x el71run >/dev/null" || [ "$($A shell getprop init.svc.b2g | tr -d '\r')" != running ] ||
        { echo "el71-phone: EL71 not running, KaiOS running"; exit 0; }
    $A shell "mkdir -p $P/out/el71; rm -f $P/out/el71/stop.log; setsid nohup sh $P/el71.sh stop </dev/null >$P/out/el71/stop.log 2>&1 &"
    if wait_kaios $P/out/el71/stop.log 'el71: stopped'; then $A shell "cat $P/out/el71/stop.log"; exit 0; fi
    echo "el71-phone: no confirmation after 120 s; check: adb shell getprop init.svc.b2g" >&2
    exit 1
    ;;
status)
    $A shell "if [ -f $P/el71.sh ]; then sh $P/el71.sh status; else echo 'el71: not installed'; fi"
    ;;
uninstall)
    if $A shell "pgrep -f [e]l71n/el71run >/dev/null"; then echo "el71-phone: EL71 mode is running, stop it first" >&2; exit 1; fi
    $A shell "appscmd uninstall el71 || appscmd uninstall http://el71.localhost/manifest.webmanifest"
    $A shell "[ -f $P/el71.sh ] && sh $P/el71.sh hook-off; pkill -x el71d; rm -rf $P; echo 'el71: removed'"
    $A shell "R=$SVC; rm -rf \$R/remote/El71; sed -i '/^El71=/d' \$R/remote_services.toml; rm -f \$R/remote_services.toml.orig
      cat \$R/remote_services.toml; echo 'el71: service El71 removed (active until the next reboot / api-daemon restart)'"
    ;;
*)
    sed -n '2,14p' "$0"; exit 1 ;;
esac
