#!/system/bin/sh
# el71.sh start [HOURS] | flash [HOURS] | stop | status | card ... | pad-pair | hook-off — EL71 mode on the Nokia 2780 Flip (M2-L; README-phone.md).
# Lives in /data/local/el71n (NOT /data/local/tmp: init.b2g.rc wipes /data/local/tmp/* at every boot), installed by
# tools/el71-phone.sh install.  The test runs of the other tasks keep using /data/local/tmp/el71n.
#   start [HOURS]  stop KaiOS (b2g + composer), run el71run --fb --evdev in the background through runh.sh (KaiOS is
#                  restored on ANY runner exit; detached watchdog wd.sh after HOURS (default 6) + 60 s).  Flash working
#                  copy user.work (+ .meta/.efa) is kept between runs: EL71 settings and files persist.
#                  Exit = EL71's own switch-off (hold the red key) -> PMIC PowerOff -> runner exit 0 -> KaiOS back.
#                  Tests: EL71_WORK=FILE (another working copy, e.g. a copy of user.work in /data/local/tmp), EL71_MMC=0
#                  (no 4:\ card), SND=0 MIC=0.
#   flash [HOURS]  flash mode ("Режим прошивки", runner --bootmode): siepatcher/V_Klay over adb forward tcp:2771
#   stop           ask the EL71-mode runner (out/el71/runner.pid) to exit (SIGINT, flash flushed), runh.sh brings KaiOS
#                  back; waits (<= 60 s).  A test runner of another task is left alone.
#   status         running or not, KaiOS state, memory
#   pad-pair [SECS|forget]  pair a Bluetooth LE gamepad (Xbox Wireless Controller) with EL71 (file $P/PAD_PAIR,
#                  bond $P/pad.bond; the pad then reconnects by itself: Xbox button)
#   hook-off       remove the boot hook of old versions (helper daemon el71d in updater-daemon; the app now uses the
#                  api-daemon service El71): puts updater-daemon.el71n-orig back.
#   card patch ARGS  firmware patches for EL71 (app «Патчи», tools/phone/patches.sh; runner rtpatch.h)
#   card get|moved|roots|ls DIR|set ON MB PATH|create [force]|source [image|sd [ON]]|sd
#                  memory card 4:\ (runner --mmc, dev/mmc.c): settings in $P/mmc.conf (MMC_ON, MMC_MB, MMC_PATH, MMC_SRC;
#                  MMC_SRC=sd: the Nokia's own microSD itself, raw (sd.sh: KaiOS unmounts it while EL71 runs); default off,
#                  256 MB, $P/mmc.img).  Image = raw disk (MBR + FAT16; above 2048 MB FAT32 = SDHC, sparse) created by
#                  el71run --mmc-format at the first start; 16..32768 MB (a file on the vfat microSD: < 4096 MB)
#                  (or 'card create').  Only paths under /data/ or a mounted /mnt/media_rw/<id> (microSD of the Nokia),
#                  ending in .img, characters A-Z a-z 0-9 . _ - + /.  A missing folder / unmounted microSD at start: EL71
#                  starts without 4:\ (out/el71/card.txt), nothing is created elsewhere.  Used by the app (service El71).
# Logs: out/el71/run.log, out/el71/wrapper.log.
P=/data/local/el71n
export EL71N_DIR=$P
# settings: $P/el71.conf, one EL71_NAME=value per line (e.g. EL71_MENU_KEY=lsoft, EL71_PAD_LIGHT_S=60); '#' comments.
# Only EL71_* names; a variable already set in the environment wins.
if [ -f $P/el71.conf ]; then
    while IFS= read -r l || [ -n "$l" ]; do
        case "$l" in
        EL71_*=*) n=${l%%=*}; v=${l#*=}
            case "$n" in *[!A-Z0-9_]*) continue ;; esac
            eval "[ -n \"\${$n+x}\" ]" || export "$n=$v" ;;
        esac
    done < $P/el71.conf
fi
# extra ELF/Java heap outside the firmware's 16 MB (runner dev/exthp.c; README-phone.md «Память для эльфов»).
# EL71_EXTHEAP_MODE (el71.conf): big (default) = ELFs get all free Nokia RAM minus EL71_EXTHEAP_RESERVE_MB (48) for
# Linux, EL71_EXTHEAP_MB is only the on switch there (87 = size if the runner has to fall back to the windows), an
# optional cap EL71_EXTHEAP_MAX_MB; windows = the old pool of at most 87 MB (two windows 47 + 40 MB), EL71_EXTHEAP_MB = size.
# The Java heap (EL71_JAVAHEAP_MB, 0 = the firmware's own 3.5 MB) is one block of the same heap.
# $P/mem.conf ('card mem set ...', app «Доп. ОЗУ»): MEM_JAVA (MB), MEM_CAP (MB, 0 = none; big only), MEM_ELF
# (MB, windows only); the file $P/NO_EXTHEAP (or EL71_EXTHEAP_MB=0) turns it off
MEM_ELF=86; MEM_JAVA=0; MEM_CAP=0
[ -f $P/mem.conf ] && . $P/mem.conf
if [ -z "${EL71_EXTHEAP_MB:-}" ]; then
    if [ "${EL71_EXTHEAP_MODE:-big}" = windows ]; then
        T=$((MEM_ELF + MEM_JAVA)); [ $MEM_JAVA -gt 0 ] && T=$((T + 1)); [ $T -gt 87 ] && T=87
    else
        T=87
        [ $MEM_CAP -gt 0 ] && [ -z "${EL71_EXTHEAP_MAX_MB:-}" ] && export EL71_EXTHEAP_MAX_MB=$MEM_CAP
    fi
    EL71_EXTHEAP_MB=$T; EL71_JAVAHEAP_MB=${EL71_JAVAHEAP_MB:-$MEM_JAVA}
fi
if [ -f $P/NO_EXTHEAP ]; then EL71_EXTHEAP_MB=0; EL71_JAVAHEAP_MB=0; fi
[ "$EL71_EXTHEAP_MB" = 0 ] && EL71_JAVAHEAP_MB=0
export EL71_EXTHEAP_MB EL71_JAVAHEAP_MB=${EL71_JAVAHEAP_MB:-0}
NAME=el71
OUT=$P/out/$NAME
WL=/sys/power/wake_lock
UD=/data/local/service/updater
cd $P || exit 1
running() { pgrep -x el71run >/dev/null; }
# the user's start has priority (2026-12-07): kill test runs of other tasks (anything not started from $P) without
# letting their wrappers restore KaiOS, and restart an EL71-mode session that is still running
kill_tests() {
    for w in $(pgrep -f "/data/local/tmp/.*runh.sh|sh /data/local/tmp/.*wd.sh"); do kill -9 $w 2>/dev/null; done
    for r in $(pgrep -x el71run); do
        case "$(readlink /proc/$r/exe 2>/dev/null)" in $P/*) ;; *) kill -9 $r 2>/dev/null ;; esac
    done
    pkill -9 -x evinj 2>/dev/null
    sleep 1
}
take_over() {
    kill_tests
    if running; then sh $P/el71.sh stop >/dev/null 2>&1; sleep 1; fi
    if running; then echo "el71: the previous runner did not stop"; exit 1; fi
}
kaios() { echo "b2g=$(getprop init.svc.b2g) composer=$(getprop init.svc.vendor.hwcomposer-2-1)"; }
# ---- memory card settings (card ...) ----
CONF=$P/mmc.conf
conf_get() { sed -n "s/^$1=//p" $CONF 2>/dev/null | head -1; }
card_load() {
    MMC_ON=$(conf_get MMC_ON); MMC_MB=$(conf_get MMC_MB); MMC_PATH=$(conf_get MMC_PATH); MMC_SRC=$(conf_get MMC_SRC)
    case "$MMC_ON" in 1) ;; *) MMC_ON=0 ;; esac
    case "$MMC_SRC" in sd) ;; *) MMC_SRC=image ;; esac
    case "$MMC_MB" in ''|*[!0-9]*) MMC_MB=256 ;; esac
    [ -n "$MMC_PATH" ] || MMC_PATH=$P/mmc.img
}
okname() { case "$1" in ''|*..*|*[!A-Za-z0-9._/+-]*) return 1 ;; esac; return 0; }
# DIR allowed for card images: /data/... or a mounted /mnt/media_rw/<id>/...; prints "ok" or the reason
dir_state() {
    okname "$1" || { echo badname; return; }
    case "$1" in
    /data|/data/*) ;;
    /mnt/media_rw/?*)
        ID=${1#/mnt/media_rw/}; ID=${ID%%/*}
        grep -q " /mnt/media_rw/$ID " /proc/mounts || { echo unmounted; return; } ;;
    *) echo badroot; return ;;
    esac
    [ -d "$1" ] || { echo nodir; return; }
    echo ok
}
fs_of() {   # file system type of the mount holding DIR
    awk -v d="$1/" '{ m=$2"/"; if (index(d, m) == 1 && length(m) > l) { l=length(m); t=$3 } } END { print t }' /proc/mounts
}
free_mb() { df -k "$1" 2>/dev/null | tail -1 | awk '{ print int($4 / 1024) }'; }
fsize_mb() { if [ -f "$1" ]; then echo $(( $(stat -c %s "$1") / 1048576 )); else echo 0; fi; }
max_mb() {  # DIR [FILE being replaced]: free space (+ old file) minus a margin (150 MB on /data, 16 MB elsewhere), <= 32768
            # (SDHC; on vfat < 4 GB per file: 4095)
    F=$(free_mb "$1"); F=${F:-0}; E=0; [ -n "${2:-}" ] && E=$(fsize_mb "$2")
    case "$1" in /data*) MG=150 ;; *) MG=16 ;; esac
    M=$((F + E - MG)); [ $M -gt 32768 ] && M=32768; [ $M -lt 0 ] && M=0
    [ "$(fs_of "$1")" = vfat ] && [ $M -gt 4095 ] && M=4095
    echo $M
}
card_info() {
    card_load
    D=${MMC_PATH%/*}; AV=$(dir_state "$D"); EX=0; SZ=0; FR=0; MX=0; FS=-
    if [ "$AV" = ok ]; then
        [ -f "$MMC_PATH" ] && { EX=1; SZ=$(fsize_mb "$MMC_PATH"); }
        FR=$(free_mb "$D"); MX=$(max_mb "$D" "$MMC_PATH"); FS=$(fs_of "$D")
    fi
    echo "on=$MMC_ON mb=$MMC_MB path=$MMC_PATH avail=$AV exists=$EX size_mb=$SZ free_mb=$FR max_mb=$MX fs=$FS src=$MMC_SRC $(sd_info)"
}
# the Nokia's microSD (sd.sh info), keys prefixed sd_: sd=0 | sd=1 sd_dev=... sd_mb=... sd_mounted=0|1 sd_fs=...
sd_info() { sh $P/sd.sh info 2>/dev/null | sed 's/ \([a-z]\)/ sd_\1/g'; }
card_save() {  # ON MB PATH SRC
    printf 'MMC_ON=%s\nMMC_MB=%s\nMMC_PATH=%s\nMMC_SRC=%s\n' "$1" "$2" "$3" "$4" > $CONF.tmp && mv -f $CONF.tmp $CONF
}
card_create() {  # [force]: image per mmc.conf
    card_load
    D=${MMC_PATH%/*}; AV=$(dir_state "$D")
    case "$MMC_PATH" in *.img) ;; *) echo "error: name must end in .img"; return 1 ;; esac
    [ "$AV" = ok ] || { echo "error: folder $D not available ($AV)"; return 1; }
    if [ -f "$MMC_PATH" ] && [ "${1:-}" != force ]; then echo "exists"; return 0; fi
    MX=$(max_mb "$D" "$MMC_PATH")
    [ "$MMC_MB" -le "$MX" ] || { echo "error: $MMC_MB MB do not fit ($MX MB max here)"; return 1; }
    [ "$MMC_MB" -ge 16 ] || { echo "error: at least 16 MB"; return 1; }
    F=$MMC_MB; [ "${1:-}" = force ] && F=$MMC_MB,force
    if $P/el71run --mmc "$MMC_PATH" --mmc-format $F >$OUT/card-create.log 2>&1; then
        echo "created $MMC_PATH $MMC_MB MB"
    else
        echo "error: $(tail -1 $OUT/card-create.log | sed 's/^ *[0-9.]* [A-Z] mmc *//')"; return 1
    fi
}
# start: prints the runner option (--mmc PATH) or nothing; the reason goes to $OUT/card.txt
card_start_arg() {
    card_load
    if [ "$MMC_ON" != 1 ]; then echo "card off" > $OUT/card.txt; return; fi
    if [ "$MMC_SRC" = sd ]; then
        # raw microSD of the Nokia: runh.sh unmounts it from KaiOS (sd.sh release, after b2g stopped) and refuses to
        # start if that fails; KaiOS mounts it again after EL71 (runh.sh restore / wd.sh / stop: sd.sh giveback)
        SD=$(sh $P/sd.sh dev)
        if [ -z "$SD" ]; then echo "card NOT inserted: no microSD in the Nokia (source sd)" > $OUT/card.txt; return; fi
        SMB=$(( $(cat /sys/block/${SD##*/}/size) / 2048 ))
        if [ $SMB -gt 32768 ]; then echo "card NOT used: microSD $SMB MB > 32768 MB (EL71 limit: SDHC, no SDXC)" > $OUT/card.txt; return; fi
        echo "card $SD (microSD of the Nokia, $SMB MB, raw)" > $OUT/card.txt
        echo "--mmc $SD"
        return
    fi
    D=${MMC_PATH%/*}; AV=$(dir_state "$D")
    if [ "$AV" != ok ]; then echo "card NOT inserted: folder $D not available ($AV)" > $OUT/card.txt; return; fi
    if [ ! -f "$MMC_PATH" ]; then
        R=$(card_create); echo "card: $R" > $OUT/card.txt
        [ -f "$MMC_PATH" ] || return
    fi
    echo "card $MMC_PATH ($(fsize_mb "$MMC_PATH") MB)" >> $OUT/card.txt
    echo "--mmc $MMC_PATH"
}
case "$1" in
start)
    take_over
    # session limit in hours; 0 (default, user 2026-12-09) = no limit
    H=${2:-0}
    if [ "$H" -gt 0 ] 2>/dev/null; then TO=$((H * 3600)); else H=0; TO=315360000; fi
    for f in el71run runh.sh wd.sh sd.sh hle.tsv img/el71-native.bin img/patches.bin img/el71-native.bin.esn; do
        [ -f $P/$f ] || { echo "el71: $P/$f missing (run tools/el71-phone.sh install on the PC)"; exit 1; }
    done
    mkdir -p $OUT
    # leave the memory cgroup of adbd / updater-daemon: init kills that whole cgroup when the service restarts
    echo $$ > /dev/memcg/cgroup.procs 2>/dev/null
    # keep the SoC awake while KaiOS (which normally manages suspend) is down; with a limit it expires by itself after
    # the session, without one runh.sh releases it when the session ends
    if [ $H -gt 0 ]; then echo "el71n $((TO + 300))000000000" > $WL 2>/dev/null; else echo el71n > $WL 2>/dev/null; fi
    rm -f $OUT/wrapper.log
    # sound (sound task): speaker route + --snd alsa when snd.sh was installed; always on (user 2026-12-07, the old
    # NO_SOUND flag is ignored); SND=0 el71.sh start = silent (tests)
    SND=${SND:-1}; [ -f $P/snd.sh ] || SND=0
    # microphone (runner --mic alsa: opened only while EL71 records, voice recorder / video); on by default, MIC=0 = none
    MIC=${MIC:-1}
    # DSP: the stub (host MIDI synthesizer, host AMR recorder, ARM decoders for MP3/AAC/WAV) by default; the full DSP
    # emulation (Teak through the block JIT) only for debugging, while the file $P/DSP_LLE exists (el71.sh card dsp
    # on|off, no app item)
    [ -f $P/DSP_LLE ] && EL71_ARGS="${EL71_ARGS:-} --dsp=lle"
    # SIM, calls, SMS and USSD through the Nokia modem (runner src/gsm: virtual card, host RR at the RR SAP + L3 network,
    # QMI bridge; docs/GSM-HLE.md); on by
    # default (user 2026-12-09), off while the file $P/NO_GSM exists (el71.sh card gsm off, app item «Связь»)
    [ -f $P/NO_GSM ] || EL71_ARGS="${EL71_ARGS:-} --sim on,imsi=modem,adn=modem,file=$P/sim.dat --modem on,calls,answer,sms,ussd,voice=$P/voice.sh"
    # with the real DSP: its thread pinned to core 3 and 40 ms of allowed lag (round 8: 0 gaps in a Java game)
    if [ -f $P/DSP_LLE ]; then export EL71_DSP_CPU=${EL71_DSP_CPU:-3} EL71_DSP_BACKLOG_MS=${EL71_DSP_BACKLOG_MS:-40}; fi
    # data cable (USART0: AT + OBEX) on tcp 127.0.0.1:2771 for tools/el71-obex.sh on the PC; EL71_CABLE=0 disables
    export EL71_CABLE=${EL71_CABLE:-2771}
    # cable detect (runner dev/cable.c): "auto" = EL71 sees the cable (DCA-510) only while a PC client is connected,
    # the file $P/NO_CABLE ('card cable off', app item «Кабель») = never; a plugged cable locks the EL71 vibra
    [ -f $P/NO_CABLE ] && export EL71_CABLE_PLUG=off
    # Bluetooth (dev/btuart.c): EL71's BT stack on the Nokia controller (/dev/smd3+smd2); EL71_BT=off disables
    export EL71_BT=${EL71_BT:-smd}
    # power (runner dev/pm.c, default on): the runner owns the "el71n" wakelock taken above and keeps it only while
    # EL71 is busy (screen lit, sound, call, BT link, cable, 180 s after the start, 15 s after a key / flip / modem
    # indication / RTC alarm / charger plug), so the Nokia suspends while EL71 idles with the screen off.
    # EL71_SUSPEND=0 in el71.conf (or the file $P/NO_SUSPEND): the wakelock stays for the whole session (as before).
    [ -f $P/NO_SUSPEND ] && EL71_SUSPEND=0
    export EL71_SUSPEND=${EL71_SUSPEND:-1}
    # own BD address instead of the EL71's (EEPROM address of the original EL71): file $P/BT_ADDR
    # (xx:xx:xx:xx:xx:xx, written once 2026-12-07; survives reboots) or EL71_BT_ADDR
    [ -z "${EL71_BT_ADDR:-}" ] && [ -f $P/BT_ADDR ] && EL71_BT_ADDR=$(cat $P/BT_ADDR)
    [ -n "${EL71_BT_ADDR:-}" ] && export EL71_BT_ADDR
    # outer display while the flip is closed (runner sublcd.c): the EL71's own screen (default, EL71_SUBLCD=mirror);
    # the file $P/SUBLCD_STATUS (or EL71_SUBLCD=status) = the runner's status screen (clock, battery, BT);
    # EL71_SUBLCD=0 or the file $P/NO_SUBLCD (survives reboots) disables it
    [ -z "${EL71_SUBLCD:-}" ] && [ -f $P/SUBLCD_STATUS ] && EL71_SUBLCD=status
    [ -f $P/NO_SUBLCD ] && EL71_SUBLCD=0
    [ -n "${EL71_SUBLCD:-}" ] && export EL71_SUBLCD
    # camera (dev/camera.c): rotation of the Nokia camera picture 0|90|180|270 (default 90) from the environment or the
    # file $P/CAM_ROT (survives reboots: adb shell 'echo 270 > /data/local/el71n/CAM_ROT'); EL71_CAM_SRC=WxH, EL71_CAM
    [ -z "${EL71_CAM_ROT:-}" ] && [ -f $P/CAM_ROT ] && EL71_CAM_ROT=$(cat $P/CAM_ROT)
    [ -n "${EL71_CAM_ROT:-}" ] && export EL71_CAM_ROT
    # memory card 4:\ (mmc.conf, 'card' below): --mmc IMAGE or nothing; EL71_MMC=0 = without 4:\ (tests)
    if [ "${EL71_MMC:-1}" = 0 ]; then MMCA=; echo "card off (EL71_MMC=0)" > $OUT/card.txt; else MMCA=$(card_start_arg); fi
    # tests: EL71_WORK=FILE = another flash working copy (e.g. a copy of user.work in /data/local/tmp), so a test session
    # never writes the user's settings/files
    WORK=${EL71_WORK:-$P/user.work}
    # firmware patches ticked in the app (patches.sh, runner rtpatch.c): applied to the working copy at every start,
    # an unticked one is undone at the next start; no $P/patches/enabled.txt = none
    export EL71_PATCHES=${EL71_PATCHES:-$P/patches}
    # raw microSD: runh.sh takes it from KaiOS after b2g is down (EL71_SDCARD=1)
    case "$MMCA" in "--mmc /dev/block/"*) SDC=1 ;; *) SDC=0 ;; esac
    EL71_SDCARD=$SDC MIC=$MIC SND=$SND FB=1 EVDEV=1 OOM_ADJ=0 setsid nohup sh $P/runh.sh $NAME none $TO --flash-work $WORK --hw sys $MMCA $EL71_ARGS \
        </dev/null >/dev/null 2>&1 &
    for i in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22 23 24 25; do
        sleep 1
        running && break
    done
    sleep 3
    if running; then
        if [ $H -gt 0 ]; then echo "el71: started (session limit ${H} h), $(kaios)"; else echo "el71: started (no session limit), $(kaios)"; fi
        echo "el71: exit = switch EL71 off (hold the red key), or 'el71.sh stop'"
        echo "el71: $(tail -1 $OUT/card.txt 2>/dev/null)"
    else
        echo "el71: runner did not start; wrapper.log:"; cat $OUT/wrapper.log; tail -20 $OUT/run.log 2>/dev/null
        echo el71n > /sys/power/wake_unlock 2>/dev/null
        exit 1
    fi
    ;;
flash)
    # "Режим прошивки" (runner --bootmode, src/bootmode.c): BROM serial boot + Chaos loader on tcp 127.0.0.1:2771 for
    # siepatcher / V_Klay on the PC (tools/el71-flash.sh: adb forward), on the same working copy user.work.  The Nokia
    # screen shows the state; the EL71 is "off" until its power key = the GREEN key (or EL71_BOOT_KEY / the file
    # $P/BOOT_KEY: green|red|ok|auto) is pressed; "back" or red held 1 s = exit -> KaiOS.  Session limit HOURS (default 2).
    # tests: EL71_WORK=FILE = another working copy (never the user's user.work).
    take_over
    H=${2:-2}
    TO=$((H * 3600))
    for f in el71run runh.sh wd.sh img/el71-native.bin img/patches.bin img/el71-native.bin.esn; do
        [ -f $P/$f ] || { echo "el71: $P/$f missing (run tools/el71-phone.sh install on the PC)"; exit 1; }
    done
    mkdir -p $OUT
    echo $$ > /dev/memcg/cgroup.procs 2>/dev/null
    echo "el71n $((TO + 300))000000000" > $WL 2>/dev/null
    rm -f $OUT/wrapper.log
    [ -z "${EL71_BOOT_KEY:-}" ] && [ -f $P/BOOT_KEY ] && EL71_BOOT_KEY=$(cat $P/BOOT_KEY)
    [ -n "${EL71_BOOT_KEY:-}" ] && export EL71_BOOT_KEY
    WORK=${EL71_WORK:-$P/user.work}
    SND=0 FB=1 EVDEV=1 OOM_ADJ=0 setsid nohup sh $P/runh.sh $NAME none $TO --flash-work $WORK \
        --bootmode=${EL71_CABLE:-2771} </dev/null >/dev/null 2>&1 &
    for i in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15; do
        sleep 1
        running && break
    done
    sleep 2
    if running; then
        echo "el71: flash mode started (tcp 127.0.0.1:${EL71_CABLE:-2771}, limit ${H} h), $(kaios)"
        echo "el71: PC: tools/el71-flash.sh siepatcher ... | vbox; green key = EL71 power key (connect);"
        echo "el71: exit = back or red held 1 s on the Nokia, or 'el71.sh stop'"
    else
        echo "el71: runner did not start; wrapper.log:"; cat $OUT/wrapper.log; tail -20 $OUT/run.log 2>/dev/null
        echo el71n > /sys/power/wake_unlock 2>/dev/null
        exit 1
    fi
    ;;
stop)
    # the EL71-mode runner only (out/el71/runner.pid of runh.sh), not a test run of another task
    RP=$(cat $OUT/runner.pid 2>/dev/null)
    [ -n "$RP" ] && [ "$(cat /proc/$RP/comm 2>/dev/null)" = el71run ] || RP=
    if [ -z "$RP" ]; then   # runh.sh without runner.pid (older install): the el71run whose parent is our runh.sh
        for p in $(pgrep -x el71run); do
            tr '\0' ' ' < /proc/$(awk '{ print $4 }' /proc/$p/stat)/cmdline 2>/dev/null | grep -q "$P/runh.sh $NAME " && RP=$p
        done
    fi
    if [ -n "$RP" ]; then
        kill -INT $RP
        for i in $(seq 1 60); do
            grep -q 'runh: restored' $OUT/wrapper.log 2>/dev/null && break
            sleep 1
        done
        [ "$(cat /proc/$RP/comm 2>/dev/null)" = el71run ] && kill -9 $RP
    elif running; then
        echo "el71: the running el71run is not the EL71 mode (a test run?): left alone"
    fi
    # no runh.sh left (killed, or never ran): bring KaiOS back here
    if ! pgrep -f "runh.sh $NAME" >/dev/null && ! running; then
        [ "$(getprop init.svc.vendor.hwcomposer-2-1)" = running ] || { start vendor.hwcomposer-2-1; sleep 1; }
        [ "$(getprop init.svc.b2g)" = running ] || start b2g
        # raw microSD still taken from KaiOS (runh.sh killed before its restore): mount it again
        [ -f $OUT/sd.held ] && sh $P/sd.sh giveback $OUT >> $OUT/wrapper.log 2>&1
    fi
    # Wi-Fi adb guard of a killed runner (dev/pm.c: tcp 5555 refused while EL71 sleeps): open again
    for t in iptables ip6tables; do
        while $t -w -D INPUT -p tcp --dport 5555 -j REJECT --reject-with tcp-reset 2>/dev/null; do :; done
    done
    echo el71n > /sys/power/wake_unlock 2>/dev/null
    echo "el71: stopped, $(kaios)"
    ;;
status)
    if running; then
        PID=$(pgrep -x el71run)
        echo "el71: RUNNING pid $PID, cmd: $(tr '\0' ' ' < /proc/$PID/cmdline | cut -c1-120), $(kaios)"
        awk '/^(VmRSS|RssAnon|RssShmem):/{printf "%s %s kB  ", $1, $2} END{print ""}' /proc/$PID/status
    else
        echo "el71: not running, $(kaios)"
    fi
    grep -E 'runh: (runner exit|restored)' $OUT/wrapper.log 2>/dev/null | tail -2
    echo "app service El71: $(grep -q '^El71=' /data/local/service/api-daemon/remote_services.toml 2>/dev/null &&
        [ -x /data/local/service/api-daemon/remote/El71/daemon ] && echo installed || echo 'NOT installed')" \
         "$(grep -q el71n $UD/updater-daemon 2>/dev/null && echo '(boot hook of an old version still on: el71.sh hook-off)')"
    ;;
card)
    mkdir -p $OUT
    case "${2:-get}" in
    get) card_info ;;
    patch)          # firmware patches (app «Патчи»): patches.sh ARGS (refresh|state|index|hdr|compat|on|off|status|check)
        shift 2
        [ -f $P/patches.sh ] || { echo "error: $P/patches.sh missing"; exit 1; }
        EL71_WORK=${EL71_WORK:-} sh $P/patches.sh "$@"
        ;;
    moved)          # overlay files moved to the Nokia's microSD after EL71 (sd.sh moveshots): the last line of out/moved.txt
        tail -1 $P/out/moved.txt 2>/dev/null || true ;;
    roots)
        echo "root $P el71"
        [ -d /data/media/0 ] && echo "root /data/media/0 phone"
        for d in /mnt/media_rw/*; do
            [ -d "$d" ] && grep -q " $d " /proc/mounts && okname "$d" && echo "root $d sd $(fs_of "$d")"
        done
        ;;
    ls)
        D=${3:-}; D=${D%/}; AV=$(dir_state "$D")
        [ "$AV" = ok ] || { echo "error: $AV"; exit 1; }
        echo "dir $D free_mb=$(free_mb "$D") max_mb=$(max_mb "$D") fs=$(fs_of "$D")"
        ls -1 "$D" 2>/dev/null | head -300 | while read -r n; do
            okname "$n" || continue
            case "$n" in .*) continue ;; esac
            if [ -d "$D/$n" ]; then echo "d $n"
            else case "$n" in *.img) [ -f "$D/$n" ] && echo "f $n $(fsize_mb "$D/$n")" ;; esac; fi
        done
        ;;
    set)
        ON=${3:-}; MB=${4:-}; PTH=${5:-}
        case "$ON" in 0|1) ;; *) echo "error: on must be 0 or 1"; exit 1 ;; esac
        case "$MB" in ''|*[!0-9]*) echo "error: size in MB"; exit 1 ;; esac
        [ "$MB" -ge 16 ] && [ "$MB" -le 32768 ] || { echo "error: size 16..32768 MB"; exit 1; }
        case "$PTH" in *.img) ;; *) echo "error: name must end in .img"; exit 1 ;; esac
        AV=$(dir_state "${PTH%/*}")
        [ "$AV" = ok ] || { echo "error: folder ${PTH%/*} not available ($AV)"; exit 1; }
        if [ ! -f "$PTH" ]; then
            MX=$(max_mb "${PTH%/*}")
            [ "$MB" -le "$MX" ] || { echo "error: $MB MB do not fit ($MX MB max here)"; exit 1; }
        fi
        card_load; card_save "$ON" "$MB" "$PTH" "$MMC_SRC"
        echo "ok"; card_info
        ;;
    source) # image (card image file, default) | sd (the Nokia's microSD itself, raw); next EL71 start
        card_load
        case "${3:-get}" in
        image|sd)
            ON=${4:-$MMC_ON}   # optional: card on/off in the same call (the sd source has no path/size to 'set')
            case "$ON" in 0|1) ;; *) echo "error: card source image|sd [0|1]"; exit 1 ;; esac
            card_save "$ON" "$MMC_MB" "$MMC_PATH" "$3"; MMC_SRC=$3; MMC_ON=$ON ;;
        get) ;;
        *) echo "error: card source [image|sd]"; exit 1 ;;
        esac
        echo "source $MMC_SRC on=$MMC_ON $(sd_info)"
        ;;
    sd) sh $P/sd.sh info ;;
    create)
        if running; then echo "error: EL71 is running (the image is in use)"; exit 1; fi
        card_create "${3:-}"
        ;;
    dsp)    # the real DSP (Teak emulation, flag $P/DSP_LLE; app item «DSP») vs the stub; takes effect at the next EL71 start
        case "${3:-get}" in
        on) touch $P/DSP_LLE ;;
        off) rm -f $P/DSP_LLE ;;
        get) ;;
        *) echo "error: card dsp [on|off]"; exit 1 ;;
        esac
        if [ -f $P/DSP_LLE ]; then echo "dsp on"; else echo "dsp off"; fi
        ;;
    mem)    # extra ELF/Java RAM (flag $P/NO_EXTHEAP = off; $P/mem.conf; app «Доп. ОЗУ»); next EL71 start
        # big mode: set JAVA [cap CAP] (old form 'set ELF JAVA': ELF ignored); windows mode: set ELF JAVA (or set JAVA)
        ME=86; MJ=0; MC=0
        [ -f $P/mem.conf ] && { MEM_ELF=86; MEM_JAVA=0; MEM_CAP=0; . $P/mem.conf; ME=$MEM_ELF; MJ=$MEM_JAVA; MC=$MEM_CAP; }
        MM=big; [ "${EL71_EXTHEAP_MODE:-big}" = windows ] && MM=windows
        case "${3:-get}" in
        on) rm -f $P/NO_EXTHEAP ;;
        off) touch $P/NO_EXTHEAP ;;
        set)
            E=$ME; J=${4:-}; C=$MC
            case "${5:-}" in
            cap) C=${6:-} ;;
            '') ;;
            *) E=$4; J=$5 ;;                     # old form ELF JAVA
            esac
            case "$E$J$C" in *[!0-9]*) echo "error: card mem set JAVA_MB [cap CAP_MB] (or ELF_MB JAVA_MB)"; exit 1 ;; esac
            case "$J" in '') echo "error: card mem set JAVA_MB [cap CAP_MB]"; exit 1 ;; esac
            E=$((E + 0)); J=$((J + 0)); C=$((C + 0))
            if [ $MM = windows ]; then
                [ $J -le 45 ] || { echo "error: Java at most 45 MB (windows mode)"; exit 1; }
                [ $((E + J)) -le 86 ] || { echo "error: ELF + Java at most 86 MB (windows mode)"; exit 1; }
                [ $((E + J)) -gt 0 ] || { echo "error: 0 + 0: use 'card mem off'"; exit 1; }
            else
                [ $J -le 64 ] || { echo "error: Java at most 64 MB"; exit 1; }
                # the Java heap is one block of the capped heap (a refused block = Java cannot start): room for ELFs too
                [ $C = 0 ] || [ $C -ge $((J + 16)) ] || { echo "error: cap at least Java + 16 MB"; exit 1; }
            fi
            printf 'MEM_ELF=%s\nMEM_JAVA=%s\nMEM_CAP=%s\n' $E $J $C > $P/mem.conf.tmp && mv -f $P/mem.conf.tmp $P/mem.conf
            ME=$E; MJ=$J; MC=$C ;;
        get) ;;
        *) echo "error: card mem [on|off|set JAVA [cap CAP]]"; exit 1 ;;
        esac
        # «mem on|off mode=big|windows java=N cap=N elf=N» (big: ELFs get all free RAM, cap 0 = none; windows: elf = size)
        if [ -f $P/NO_EXTHEAP ]; then S=off; else S=on; fi
        echo "mem $S mode=$MM java=$MJ cap=$MC elf=$ME"
        ;;
    gsm)    # SIM/calls/SMS/USSD through the Nokia modem: on (default) | off (flag $P/NO_GSM; app «Связь»); next EL71 start
        case "${3:-get}" in
        on) rm -f $P/NO_GSM ;;
        off) touch $P/NO_GSM ;;
        get) ;;
        *) echo "error: card gsm [on|off]"; exit 1 ;;
        esac
        if [ -f $P/NO_GSM ]; then echo "gsm off"; else echo "gsm on"; fi
        ;;
    cable)  # data cable detect: auto (plugged while a PC client is connected) | off (flag $P/NO_CABLE); next EL71 start
        case "${3:-get}" in
        auto) rm -f $P/NO_CABLE ;;
        off) touch $P/NO_CABLE ;;
        get) ;;
        *) echo "error: card cable [auto|off]"; exit 1 ;;
        esac
        if [ -f $P/NO_CABLE ]; then echo "cable off"; else echo "cable auto"; fi
        ;;
    *) echo "error: card get|patch ...|roots|ls DIR|set ON MB PATH|create [force]|source [image|sd]|sd|dsp [on|off]|mem [on|off|set JAVA [cap CAP]]|cable [auto|off]|gsm [on|off]"; exit 1 ;;
    esac
    ;;
pad-pair)
    # Bluetooth gamepad (runner dev/btpad.c): the runner looks for a pad in pairing mode for ${2:-60} s (now if EL71
    # runs, else at the next start); Xbox controller: hold its pair button until the logo blinks fast.  The bond is
    # kept in $P/pad.bond (KaiOS's own Bluetooth pairings are not touched).  'pad-pair forget' deletes the bond.
    if [ "${2:-}" = forget ]; then rm -f $P/pad.bond $P/PAD_PAIR; echo "el71: gamepad bond deleted"; exit 0; fi
    echo "${2:-60}" > $P/PAD_PAIR
    if running; then echo "el71: gamepad pairing for ${2:-60} s: put the pad in pairing mode now"
    else echo "el71: gamepad pairing at the next start ('el71.sh start')"; fi
    ;;
hook-off)
    if [ -f $UD/updater-daemon.el71n-orig ]; then
        mv -f $UD/updater-daemon.el71n-orig $UD/updater-daemon && echo "el71: boot hook removed (original updater-daemon back)"
    else echo "el71: boot hook not installed"; fi
    ;;
*)
    sed -n '2,26p' $0; exit 1 ;;
esac
