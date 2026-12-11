#!/bin/sh
# install.sh install | start [HOURS] | stop | status | uninstall — "NOKLA CF76" (BenQ-Siemens EL71 firmware running
# natively) on a rooted Nokia 2780 Flip (TA-1420, KaiOS 3.1, root adb).  Run on the PC; everything comes from ./phone.
#   install    push phone/* to /data/local/el71n (files whose md5 differs), install the api-daemon remote service El71
#              (/data/local/service/api-daemon/remote/El71/daemon + line El71=3 in remote_services.toml, backup
#              remote_services.toml.orig) and the KaiOS app "EL71" (appscmd).  EL71's flash working copy user.work
#              (its settings and files) is made by el71run from the clean image at the first start and kept by later
#              installs (FORCE_FLASH=1: start again from a clean flash; the old one is kept as user.work.bak).
#              Settings: el71.conf.example is installed next to it (copy it to el71.conf).  A random Bluetooth address
#              (BT_ADDR) is created once.  After the first install reboot the phone once (or RESTART_API=1: restart
#              api-daemon right away = KaiOS restarts).
#   start [H]  start EL71 now (default: no session limit): KaiOS stops, EL71 takes the screen and the keys.
#   stop       stop EL71, KaiOS comes back (USB adb drops for 5-30 s meanwhile).
#   status     state of EL71 on the phone.
#   uninstall  remove the app, the El71 service and /data/local/el71n (incl. EL71's flash = all EL71 settings/files!).
# Env: ADB_SERIAL (default: the first device of `adb devices`), ADB_WIFI (e.g. 192.168.1.50:5555, tried as well).
set -u
D=$(cd "$(dirname "$0")" && pwd)
PH=$D/phone
P=/data/local/el71n
SVC=/data/local/service/api-daemon
pick() {
    for S in ${ADB_SERIAL:-$(adb devices 2>/dev/null | awk 'NR>1 && $2=="device" {print $1; exit}')} ${ADB_WIFI:-}; do
        case $S in *:*) adb connect $S >/dev/null 2>&1 ;; esac
        [ "$(adb -s $S get-state 2>/dev/null)" = device ] && { A="adb -s $S"; return 0; }
    done
    return 1
}
command -v adb >/dev/null || { echo "install.sh: adb missing (Debian/Ubuntu: sudo apt install adb)" >&2; exit 1; }
case "${1:-}" in install|start|stop|status|uninstall) ;; *) sed -n '2,16p' "$0"; exit 1 ;; esac
pick || { echo "install.sh: phone not reachable over adb" >&2; exit 1; }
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
push_if_changed() {   # LOCAL REMOTE
    L=$(md5sum < "$1" | cut -c1-32)
    R=$($A shell "md5sum $2 2>/dev/null" | cut -c1-32)
    [ "$L" = "$R" ] && return 0
    echo "install.sh: pushing $(basename "$1") ($(($(stat -c %s "$1") / 1024)) KB)"
    $A push "$1" "$2" >/dev/null
}
case "$1" in
install)
    [ "$($A shell id -u | tr -d '\r')" = 0 ] || { echo "install.sh: adb is not root (jailbroken phone with root adbd needed)" >&2; exit 1; }
    $A shell "command -v appscmd >/dev/null && [ -d $SVC ]" ||
        { echo "install.sh: appscmd or $SVC missing (KaiOS 3.1 jailbreak needed, see README.md)" >&2; exit 1; }
    if $A shell "pgrep -f [e]l71n/el71run >/dev/null"; then echo "install.sh: EL71 is running, stop it first" >&2; exit 1; fi
    for f in el71run el71-native.bin el71-native.bin.esn patches.bin hle.tsv native-ranges.tsv syms.tsv el71.sh runh.sh wd.sh sd.sh \
             snd.sh voice.sh patches.sh camgrab gpugl TimGM6mb.sf2 el71-svc-daemon el71-app.zip el71.conf.example; do
        [ -f "$PH/$f" ] || { echo "install.sh: $PH/$f missing" >&2; exit 1; }
    done
    $A shell "mkdir -p $P/img $P/out $P/patches/vkp" || exit 1
    push_if_changed "$PH/el71-native.bin" $P/img/el71-native.bin &&
    push_if_changed "$PH/patches.bin" $P/img/patches.bin &&
    push_if_changed "$PH/el71-native.bin.esn" $P/img/el71-native.bin.esn &&
    push_if_changed "$PH/el71run" $P/el71run &&
    push_if_changed "$PH/hle.tsv" $P/hle.tsv &&
    push_if_changed "$PH/native-ranges.tsv" $P/img/native-ranges.tsv &&
    push_if_changed "$PH/syms.tsv" $P/syms.tsv &&
    push_if_changed "$PH/TimGM6mb.sf2" $P/TimGM6mb.sf2 &&
    push_if_changed "$PH/gpugl" $P/gpugl || exit 1
    for f in el71.sh runh.sh wd.sh sd.sh snd.sh voice.sh patches.sh camgrab el71.conf.example; do $A push "$PH/$f" $P/$f >/dev/null || exit 1; done
    # EL71's flash working copy (settings, files): el71run creates $P/user.work from the image at the first start and
    # carries EL71's own writes over when the image changes.  FORCE_FLASH=1: set it aside, the next start is clean.
    if $A shell "[ -f $P/user.work ]"; then
        if [ "${FORCE_FLASH:-0}" = 1 ]; then
            $A shell "mv -f $P/user.work $P/user.work.bak; mv -f $P/user.work.meta $P/user.work.meta.bak 2>/dev/null; rm -f $P/user.work.flashlog $P/user.work.usersites $P/user.work.efa; true"
            echo "install.sh: EL71 flash set aside as user.work.bak; the next start begins with a clean flash"
        else
            echo "install.sh: keeping the EL71 flash working copy already on the phone (FORCE_FLASH=1 starts clean)"
        fi
    else
        echo "install.sh: EL71's flash working copy is created at the first start"
    fi
    # firmware patches from the app (patches.sh): curl on the Nokia uses the system CA store; the PC's CA bundle goes
    # along as a fallback (patches/cacert.pem) when there is one
    [ -f /etc/ssl/certs/ca-certificates.crt ] && push_if_changed /etc/ssl/certs/ca-certificates.crt $P/patches/cacert.pem
    # own Bluetooth address (Siemens OUI 00:0D:41 + random) instead of the one in the flash EEPROM
    $A shell "[ -s $P/BT_ADDR ]" || {
        B=$(od -An -N3 -tx1 /dev/urandom | tr -d ' \n' | tr a-f A-F | sed 's/\(..\)\(..\)\(..\)/\1:\2:\3/')
        $A shell "echo 00:0D:41:$B > $P/BT_ADDR"; echo "install.sh: Bluetooth address 00:0D:41:$B"; }
    $A shell "chmod 755 $P/el71run $P/runh.sh $P/wd.sh $P/sd.sh $P/el71.sh $P/snd.sh $P/patches.sh $P/camgrab $P/gpugl; chmod 700 $P" || exit 1
    # api-daemon remote service El71 (root api-daemon spawns it for the app; it runs el71.sh via su)
    $A push "$PH/el71-svc-daemon" /data/local/tmp/el71-svc-daemon >/dev/null || exit 1
    NEW=$($A shell "R=$SVC; [ -f \$R/remote_services.toml.orig ] || cp -p \$R/remote_services.toml \$R/remote_services.toml.orig
      mkdir -p \$R/remote/El71; cmp -s /data/local/tmp/el71-svc-daemon \$R/remote/El71/daemon && N=0 || N=1
      mv -f /data/local/tmp/el71-svc-daemon \$R/remote/El71/daemon; chmod 755 \$R/remote/El71 \$R/remote/El71/daemon
      chown -R 10003:10003 \$R/remote/El71; chcon u:object_r:system_data_file:s0 \$R/remote/El71/daemon 2>/dev/null
      grep -q '^El71=' \$R/remote_services.toml || { echo El71=3 >> \$R/remote_services.toml; N=1; }; echo \$N" | tr -d '\r')
    $A push "$PH/el71-app.zip" /data/local/tmp/el71-app.zip >/dev/null || exit 1
    echo "install.sh: installing the KaiOS app EL71"
    $A shell "appscmd install /data/local/tmp/el71-app.zip; rm -f /data/local/tmp/el71-app.zip"
    if [ "$NEW" = 1 ]; then
        if [ "${RESTART_API:-0}" = 1 ]; then
            echo "install.sh: restarting api-daemon (KaiOS restarts)"; $A shell "stop api-daemon; start api-daemon"
        else
            echo "install.sh: service El71 new/changed: REBOOT the phone once (adb reboot) or rerun with RESTART_API=1"
        fi
    fi
    $A shell "sh $P/el71.sh status"
    ;;
start)
    $A shell "sh $P/el71.sh start ${2:-}"
    ;;
stop)
    $A shell "pgrep -x el71run >/dev/null" || [ "$($A shell getprop init.svc.b2g | tr -d '\r')" != running ] ||
        { echo "install.sh: EL71 not running, KaiOS running"; exit 0; }
    $A shell "mkdir -p $P/out/el71; rm -f $P/out/el71/stop.log; setsid nohup sh $P/el71.sh stop </dev/null >$P/out/el71/stop.log 2>&1 &"
    if wait_kaios $P/out/el71/stop.log 'el71: stopped'; then $A shell "cat $P/out/el71/stop.log"; exit 0; fi
    echo "install.sh: no confirmation after 120 s; check: adb shell getprop init.svc.b2g" >&2
    exit 1
    ;;
status)
    $A shell "if [ -f $P/el71.sh ]; then sh $P/el71.sh status; else echo 'el71: not installed'; fi"
    ;;
uninstall)
    if $A shell "pgrep -f [e]l71n/el71run >/dev/null"; then echo "install.sh: EL71 is running, stop it first" >&2; exit 1; fi
    $A shell "appscmd uninstall el71 || appscmd uninstall http://el71.localhost/manifest.webmanifest"
    $A shell "rm -rf $P; echo 'el71: removed'"
    $A shell "R=$SVC; rm -rf \$R/remote/El71; sed -i '/^El71=/d' \$R/remote_services.toml; rm -f \$R/remote_services.toml.orig
      cat \$R/remote_services.toml; echo 'el71: service El71 removed (active until the next reboot / api-daemon restart)'"
    ;;
esac
