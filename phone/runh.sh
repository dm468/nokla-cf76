#!/system/bin/sh
# runh.sh NAME SCN TIMEOUT_S [el71run args...] — headless el71run session on the phone (M2-T1, DESIGN §6.2).
# Runs in /data/local/tmp/el71n; KaiOS (b2g, composer) is NOT stopped.  Output in out/NAME/:
#   run.log (runner log), NN-*.png + last.png (frames, last.png also at exit), mem.tsv (RSS/CPU every 5 s),
#   wrapper.log (this script).  Safety:
#   - trap EXIT INT TERM HUP -> stop the runner (INT, then KILL), make sure b2g/composer are running, restore backlight;
#   - detached watchdog wd.sh (own session, survives adb, kill -9 and pkill -f of this script): kills OUR el71run
#     (out/NAME/runner.pid) after TIMEOUT+60 s and starts composer/b2g if down and no other runner session is left;
#   - only our own runner is ever killed; KaiOS/backlight are not touched while another el71run session runs;
#   - memory guard: runner killed if RssAnon+RssShmem > MEMKILL_KB (default 61440 + the ext heap) or MemAvailable <
#     MINAVAIL_KB (40960; 20480 with the big ELF heap, which keeps 48 MB itself);
#   - oom_score_adj of the runner = OOM_ADJ (default 0: KaiOS keeps priority).
# FB=1 (M2-T4, user-authorised "Siemens session"): stop b2g + vendor.hwcomposer-2-1 (nobody else holds fb0), run the
#   runner with --fb $FB_ARGS instead of --headless; every scenario shot is followed (~0.5 s later) by a raw read-back
#   of fb0 into out/NAME/NN-fb.raw (240x320 RGB565, 512-byte stride) for tools/fb-compare.py.  restore() starts the
#   composer, then b2g, and waits until both run (this resets the USB gadget: adb over USB drops for 5-30 s, so
#   tools/run-phone.sh starts this script detached and polls wrapper.log for "runh: restored").
# EVDEV=1 (M2-T5): runner gets --evdev (grabs the Nokia keys, flip -> slider; emergency exit END 3 s / '*'+'#' 1 s);
#   EVDEV=nograb: --evdev-nograb.  INJ=FILE.inj: before the runner start $D/evinj (uinput test device
#   "el71n-inject") playing scn/FILE.inj, log out/NAME/evinj.log, fb0 read-backs out/NAME/NN-NAME.raw;
#   INJSH=FILE.sh: sh scn/FILE.sh OUTDIR after the runner start (e.g. sendevent into the real nodes, EVDEV=nograb).
#   Both are killed in restore() before KaiOS is started again.  SCN "none" = no --scn (runner runs until the
#   emergency exit, its own end or TIMEOUT).
# EL71_SDCARD=1 (el71.sh card source sd): the runner gets the Nokia's microSD raw (--mmc /dev/block/mmcblkN); after
#   b2g is stopped (its AutoMounter would mount it again) sd.sh release unmounts it through vold, and the session is
#   NOT started if that fails; restore() (and wd.sh, el71.sh stop) give it back: sd.sh giveback (log out/NAME/sd.log).
# CRASH_SCREEN=1 (default in EL71 mode: NAME el71 with FB=1; 0 = off): runner --crash-screen (src/crash.c): on a firmware
#   crash the Nokia shows "EL71 crashed" + report out/NAME/crash-*.txt/.png; Restart = runner exit 75 -> this script
#   cleans up (runner helpers, GPU helper, card helper el71-sdfs, torch, mic route) and starts the runner again with the
#   same options, KaiOS stays stopped and the microSD stays taken; at most RESTART_MAX (3) restarts per 10 minutes, then
#   the screen offers only Exit.  A firmware software reset (exit 5, e.g. "reset to factory settings") restarts the same
#   way.  The GPU helper is re-made with the composer started briefly (no b2g: no KaiOS UI); RESTART_GPU=0: restart
#   without it (ELFs fall back to TinyGL).
D=${EL71N_DIR:-/data/local/tmp/el71n}   # M2-L: EL71 mode runs from /data/local/el71n
cd $D || exit 1
NAME=$1; SCN=$2; TO=$3; shift 3
RARGS="$*"   # the runner options of every run (restarts use the same)
OUT=$D/out/$NAME
OOM_ADJ=${OOM_ADJ:-0}
FB=${FB:-0}
FB_ARGS=${FB_ARGS:-}
EVDEV=${EVDEV:-0}
SND=${SND:-0}   # sound task: 1 = speaker route (snd.sh on/off) + runner --snd alsa (EL71 sound -> pcmC0D0p)
[ -f /data/local/tmp/el71n/NO_SOUND ] && SND=0   # user request 2026-12-06: no sound until further notice
[ -f $D/NO_SOUND ] && SND=0                     # EL71 mode: permanent switch (README-phone.md)
# microphone (--dsp=lle only: the EL71 recorder runs in the DSP): 1 = runner --mic alsa, the Nokia mic is opened
# and routed (snd.sh micon/micoff) only while EL71 records; the file $D/NO_MIC disables it.  Capture is silent.
MIC=${MIC:-0}
[ -f $D/NO_MIC ] && MIC=0
INJ=${INJ:-}
INJSH=${INJSH:-}
CRASH_SCREEN=${CRASH_SCREEN:-}
[ -z "$CRASH_SCREEN" ] && { [ "$NAME" = el71 ] && [ "$FB" = 1 ] && CRASH_SCREEN=1 || CRASH_SCREEN=0; }
RESTART_MAX=${RESTART_MAX:-3}
# extra ELF heap (runner dev/exthp.c; EL71_EXTHEAP_MB != 0): its memory is RssAnon of the runner too.  windows mode:
# up to EL71_EXTHEAP_MB more; big mode (EL71_EXTHEAP_MODE unset/big, 2026-12-12): ELFs may take hundreds of MB, the
# runner itself refuses mallocs below EL71_EXTHEAP_RESERVE_MB (48) of MemAvailable, so only a lower MemAvailable guard
EXT_KB=0
if [ "${EL71_EXTHEAP_MB:-0}" != 0 ]; then
    if [ "${EL71_EXTHEAP_MODE:-big}" = windows ]; then EXT_KB=$((EL71_EXTHEAP_MB * 1024)); else EXT_KB=1048576; fi
fi
MEMKILL_KB=${MEMKILL_KB:-$((61440 + EXT_KB))}
if [ $EXT_KB -ge 1048576 ]; then MINAVAIL_KB=${MINAVAIL_KB:-20480}; else MINAVAIL_KB=${MINAVAIL_KB:-40960}; fi
BL=/sys/class/leds/lcd-backlight/brightness
BL0=$(cat $BL)
if pgrep -x el71run >/dev/null; then echo "runh: el71run already running" >&2; exit 1; fi
mkdir -p $OUT; rm -f $OUT/run.log $OUT/run.prev.log $OUT/mem.tsv
for f in $OUT/*.png; do case ${f##*/} in crash-*) ;; *) rm -f "$f" ;; esac; done   # crash reports stay (the runner keeps 10)
exec > $OUT/wrapper.log 2>&1
echo "runh: $(date) name=$NAME scn=$SCN timeout=$TO oom_adj=$OOM_ADJ fb=$FB evdev=$EVDEV inj=$INJ$INJSH crash_screen=$CRASH_SCREEN b2g=$(getprop init.svc.b2g) bl=$BL0 args=$*"
WDT=$((TO + 60))
setsid nohup sh $D/wd.sh $NAME $WDT </dev/null >/dev/null 2>&1 &
WD=$!
RP=
GP=
DP=
IP=
SP=
# main el71run processes (not a runner's forked helpers, e.g. the camera launcher), except the PIDs given: another
# session (the user's EL71 mode, or another test).  Only our own runner is ever killed, and KaiOS / the backlight
# are not touched while another session runs (it owns fb0: starting b2g/composer under it = flicker, KaiOS UI)
other_runners() {
    for p in $(pgrep -x el71run); do
        case " $* " in *" $p "*) continue ;; esac
        pp=$(awk '{ print $4 }' /proc/$p/stat 2>/dev/null)
        [ -n "$pp" ] && [ "$pp" != "$1" ] && [ "$(cat /proc/$pp/comm 2>/dev/null)" != el71run ] && echo -n "$p "
    done
}
svc_wait() {   # svc_wait STATE: both display services in STATE (max ~15 s)
    for i in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15; do
        [ "$(getprop init.svc.b2g)" = $1 ] && [ "$(getprop init.svc.vendor.hwcomposer-2-1)" = $1 ] && return 0
        sleep 1
    done
    return 1
}
# GPU helper: fully gone (EGL context + gralloc buffers released) BEFORE the composer and b2g start again.  It
# exits by itself when the runner's socket closes; TERM, 3 s, then KILL, and wait until the pid is gone.
gpu_stop() {
    if [ -n "$GP" ]; then
        kill $GP 2>/dev/null
        for i in 1 2 3 4 5 6; do kill -0 $GP 2>/dev/null || break; sleep 0.5; done
        kill -0 $GP 2>/dev/null && { kill -9 $GP; echo "runh: gpu helper killed -9"; }
        for i in 1 2 3 4 5 6 7 8 9 10; do kill -0 $GP 2>/dev/null || break; sleep 0.2; done
        kill -0 $GP 2>/dev/null && echo "runh: gpu helper pid $GP still there" || echo "runh: gpu helper gone"
        GP=
    fi
}
# start $GPU_DAEMON and wait for its "ready" line (the composer must be running: a new EGL context hangs without it)
gpu_start() {
    $GPU_DAEMON -d el71n-gpu 320x240 > $OUT/gpugl.log 2>&1 </dev/null &
    GP=$!
    for i in 1 2 3 4 5 6 7 8 9 10; do grep -q "ready on" $OUT/gpugl.log && break; sleep 0.5; done
    echo "runh: gpu helper: $(head -2 $OUT/gpugl.log | tr '\n' ' ')"
    export EL71_GPU_SOCK=el71n-gpu
}
restore() {
    trap - EXIT
    trap '' INT TERM HUP     # the USB gadget reset (start b2g) may hang up adb: finish the restore anyway
    [ -n "$DP" ] && kill $DP 2>/dev/null
    [ -n "$SP" ] && kill $SP 2>/dev/null
    # KIDS: the runner's forked helpers as last seen by the monitor loop (the runner may be gone already)
    if [ -n "$RP" ] && kill -0 $RP 2>/dev/null; then
        KIDS=$(pgrep -P $RP -x el71run)   # its forked helpers (before they are re-parented)
        kill -INT $RP; for i in 1 2 3 4 5 6 7 8 9 10; do kill -0 $RP 2>/dev/null || break; sleep 0.5; done
        kill -9 $RP 2>/dev/null && echo "runh: runner killed -9"
    fi
    # own runner only (never pkill: that also killed the user's EL71 session when a test ended); its forked helpers
    # (PR_SET_PDEATHSIG) follow it
    for k in $KIDS; do [ "$(cat /proc/$k/comm 2>/dev/null)" = el71run ] && kill -9 $k 2>/dev/null; done
    [ -n "$IP" ] && kill -9 $IP 2>/dev/null   # own uinput test device gone before KaiOS starts
    gpu_stop
    OTHER=$(other_runners $RP $KIDS)
    # a test that injected "flip closed" into the real hall node and died before reopening: put the kernel key
    # state back to open (the flip is physically open during the tests), otherwise KaiOS believes it is closed
    if [ -f $OUT/evinj.log ] && grep 'nodekey /dev/input/event2' $OUT/evinj.log | tail -1 | grep -q ' 249 1 ('; then
        sendevent /dev/input/event2 1 249 0 && sendevent /dev/input/event2 0 0 0 &&
            echo "runh: injected flip open into event2 (test left it closed)"
    fi
    [ "$SND" = 1 ] && sh $D/snd.sh off && echo "runh: speaker route off"
    [ "$MIC" = 1 ] && sh $D/snd.sh micoff
    if [ -n "$OTHER" ]; then
        echo "runh: another el71run session is running (pid $OTHER): KaiOS and backlight left alone"
    else
        [ "$(cat $BL)" = "$BL0" ] || echo $BL0 > $BL
        # EL71 torch/flash LED (dev/flashled.c switches it off itself; this covers a runner killed with -9)
        echo 0 > /sys/class/leds/flashlight/brightness 2>/dev/null
        [ "$(getprop init.svc.vendor.hwcomposer-2-1)" = running ] || { start vendor.hwcomposer-2-1; sleep 1; }
        [ "$(getprop init.svc.b2g)" = running ] || start b2g
        svc_wait running || echo "runh: services not running yet"
        # el71.sh takes the "el71n" wakelock for the session (no expiry when the session has no time limit)
        echo el71n > /sys/power/wake_unlock 2>/dev/null
        echo el71n_evt > /sys/power/wake_unlock 2>/dev/null   # timed event lock of the runner's power manager
    fi
    # raw microSD (EL71_SDCARD=1): the runner is gone (its O_EXCL fd closed), KaiOS gets the card back: b2g's
    # AutoMounter mounts it when b2g starts, sd.sh mounts it through vold otherwise (detached: restore not delayed)
    [ -f $OUT/sd.held ] && { setsid nohup sh $D/sd.sh giveback $OUT >> $OUT/sd.log 2>&1 </dev/null & echo "runh: microSD giveback started"; }
    # overlay shots/videos -> the Nokia's microSD (KaiOS's /sdcard) when it is mounted (image-card sessions; the giveback
    # above does it itself after the remount)
    [ -f $OUT/sd.held ] || [ ! -f $D/sd.sh ] || sh $D/sd.sh moveshots >> $OUT/sd.log 2>&1
    # wd.sh sits in "sleep": sh defers SIGTERM until the sleep ends and would then still run its pkill of ANY el71run
    # (killed later test runs at random): kill its sleep child first, then the script itself
    rm -f $OUT/runner.pid
    for w in $WD $(pgrep -f "$D/wd.sh $NAME $WDT"); do pkill -9 -P $w sleep 2>/dev/null; kill -9 $w 2>/dev/null; done
    echo "runh: restored, b2g=$(getprop init.svc.b2g) hwc=$(getprop init.svc.vendor.hwcomposer-2-1) bl=$(cat $BL)"
}
trap restore EXIT
trap 'echo "runh: signal"; exit 130' INT TERM HUP
MODE=--headless
if [ "$FB" = 1 ]; then
    # cameraserver forgets the allowed user after its own restart; b2g's permission service must answer
    # notifySystemEvent(USER_SWITCHED,[0]), so send it while b2g still runs (camgrab's late retry hangs)
    timeout 3 service call media.camera 15 i32 1 i32 1 i32 0 >/dev/null 2>&1
    # GPU helper (tuxracer port/gpu): its EGL context must exist before the composer stops (a new one hangs after)
    # default: the installed helper next to el71run (EL71_GPU=0 or GPU_DAEMON=none: off)
    [ -z "${GPU_DAEMON:-}" ] && [ "${EL71_GPU:-}" != 0 ] && [ -x $D/gpugl ] && GPU_DAEMON=$D/gpugl
    [ "${GPU_DAEMON:-}" = none ] && GPU_DAEMON=
    [ -n "${GPU_DAEMON:-}" ] && gpu_start
    stop b2g; stop vendor.hwcomposer-2-1
    svc_wait stopped || echo "runh: services did not stop: b2g=$(getprop init.svc.b2g) hwc=$(getprop init.svc.vendor.hwcomposer-2-1)"
    sleep 1
    echo "runh: stopped b2g=$(getprop init.svc.b2g) hwc=$(getprop init.svc.vendor.hwcomposer-2-1) fb0 holders:$(for p in /proc/[0-9]*; do ls -l $p/fd 2>/dev/null | grep -q graphics/fb0 && echo -n " $(cat $p/comm)"; done)"
    MODE="--fb $FB_ARGS"
fi
if [ "${EL71_SDCARD:-0}" = 1 ]; then
    if [ "$(getprop init.svc.b2g)" != stopped ]; then echo "runh: raw microSD needs b2g stopped (FB=1): not starting"; exit 1; fi
    rm -f $OUT/sd.log
    if ! sh $D/sd.sh release $OUT > $OUT/sd.log 2>&1; then
        cat $OUT/sd.log; echo "runh: microSD could not be taken from KaiOS: not starting"; exit 1
    fi
    cat $OUT/sd.log
fi
case $EVDEV in 1) MODE="$MODE --evdev" ;; nograb) MODE="$MODE --evdev-nograb" ;; esac
if [ "$SND" = 1 ]; then sh $D/snd.sh on; echo "runh: speaker route on"; MODE="$MODE --snd alsa"; fi
# no speaker but a WAV of what EL71 would play (tests: SND_WAV=PATH; never a device)
[ "$SND" != 1 ] && [ -n "${SND_WAV:-}" ] && MODE="$MODE --snd wav:$SND_WAV"
if [ "$MIC" = 1 ]; then export EL71_MIC_SH=$D/snd.sh; MODE="$MODE --mic alsa"; fi
if [ "$CRASH_SCREEN" = 1 ]; then
    MODE="$MODE --crash-screen"
    export EL71_UTC_OFFSET=$(date +%z)   # the static runner has no Android tzdata: time zone of the crash time
fi
SCNARG="--scn $D/scn/$SCN"
[ "$SCN" = none ] && SCNARG=
rm -f $OUT/*.raw $OUT/evinj.log $OUT/inj.log
if [ -n "$INJ" ]; then
    $D/evinj -w $OUT/run.log $D/scn/$INJ $OUT > $OUT/evinj.log 2>&1 </dev/null &
    IP=$!
    sleep 1
fi
# after a crash-screen Restart (exit 75) or a firmware reset (exit 5): everything of the old runner gone, KaiOS stays
# stopped, the microSD stays taken (raw mode: the runner reopens it), the wakelock stays; returns 1 if a restart is unsafe
prepare_restart() {
    [ -n "$DP" ] && kill $DP 2>/dev/null; DP=
    for k in $KIDS; do [ "$(cat /proc/$k/comm 2>/dev/null)" = el71run ] && kill -9 $k 2>/dev/null; done; KIDS=
    # EL71's 4:\ in Linux file mode: the runner's card helper el71-sdfs syncs and unmounts at the runner's exit
    i=0; while [ $i -lt 30 ] && grep -qx el71-sdfs /proc/[0-9]*/comm 2>/dev/null; do sleep 1; i=$((i + 1)); done
    if grep -qx el71-sdfs /proc/[0-9]*/comm 2>/dev/null; then echo "runh: card helper el71-sdfs still running after 30 s: no restart"; return 1; fi
    [ $i -gt 0 ] && echo "runh: card helper el71-sdfs gone after ${i} s"
    gpu_stop
    echo 0 > /sys/class/leds/flashlight/brightness 2>/dev/null
    [ "$MIC" = 1 ] && sh $D/snd.sh micoff
    sync                     # the flash working copy (the runner fdatasyncs it at exit; this covers a killed one)
    if [ -n "${GPU_DAEMON:-}" ]; then
        if [ "${RESTART_GPU:-1}" = 1 ]; then
            # a new EGL context needs the composer (gralloc waits for vendor.display.config): start it alone, without
            # b2g (no KaiOS UI, no USB gadget reset), make the context, stop it again
            start vendor.hwcomposer-2-1
            for i in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20; do
                [ "$(getprop init.svc.vendor.hwcomposer-2-1)" = running ] && break; sleep 0.5
            done
            sleep 1
            gpu_start
            stop vendor.hwcomposer-2-1
            for i in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20; do
                [ "$(getprop init.svc.vendor.hwcomposer-2-1)" = stopped ] && break; sleep 0.5
            done
            sleep 1
            echo "runh: composer for the GPU helper: $(getprop init.svc.vendor.hwcomposer-2-1) again"
        else
            unset EL71_GPU_SOCK; echo "runh: restart without the GPU helper (RESTART_GPU=0)"
        fi
    fi
    [ -f $OUT/run.log ] && mv -f $OUT/run.log $OUT/run.prev.log
    return 0
}
T0=$(date +%s)
TS=$T0
RESTARTS=
NRUN=0
echo "t_s	VmRSS	RssAnon	RssFile	RssShmem	VmHWM	cpu_ticks	MemAvail" > $OUT/mem.tsv
while :; do
    NRUN=$((NRUN + 1))
    # restart budget: RESTART_MAX restarts in 10 minutes; used up -> the crash screen offers only Exit
    NOW=$(date +%s); R=; for t in $RESTARTS; do [ $((NOW - t)) -lt 600 ] && R="$R $t"; done; RESTARTS=$R
    set -- $RESTARTS; NR=$#
    if [ $NR -lt $RESTART_MAX ]; then export EL71_CRASH_RESTART=1; else export EL71_CRASH_RESTART=0; fi
    set -- $RARGS
    sh -c "echo $OOM_ADJ > /proc/self/oom_score_adj; exec $D/el71run --image $D/img/el71-native.bin --hle $D/hle.tsv \
      $MODE --seccomp --png $OUT $SCNARG --log $OUT/run.log $*" </dev/null &
    RP=$!
    echo $RP > $OUT/runner.pid   # for wd.sh and el71.sh stop: they kill this runner only
    [ $NRUN -gt 1 ] && echo "runh: runner restarted (run $NRUN, pid $RP)"
    if [ $NRUN = 1 ] && [ -n "$INJSH" ]; then sh $D/scn/$INJSH $OUT > $OUT/inj.log 2>&1 </dev/null & SP=$!; fi
    if [ "$FB" = 1 ]; then
        # fb0 read-back after every scenario shot (second fd: the panel stays on, the runner keeps its own fd); ends
        # with the runner
        sh -c "n=0; while kill -0 $RP 2>/dev/null; do c=\$(grep -c 'I scn   shot ' $OUT/run.log 2>/dev/null); c=\${c:-0};
          while [ \$n -lt \$c ]; do n=\$((n + 1)); sleep 0.5; f=$OUT/\$(printf %02d \$n)-fb.raw;
            dd if=/dev/graphics/fb0 of=\$f bs=4096 count=80 2>/dev/null; echo \"runh: fb0 read-back \$f\"; done; sleep 0.3; done" &
        DP=$!
    fi
    T1=$(date +%s)
    RC=
    while :; do
        if ! kill -0 $RP 2>/dev/null; then wait $RP; RC=$?; break; fi
        KIDS=$(pgrep -P $RP -x el71run)   # its forked helpers (camera launcher): known after it is gone
        T=$(($(date +%s) - T0))
        S=/proc/$RP/status
        set -- $(awk '/^(VmRSS|RssAnon|RssFile|RssShmem|VmHWM):/{v[$1]=$2} END{print v["VmRSS:"]+0, v["RssAnon:"]+0, v["RssFile:"]+0, v["RssShmem:"]+0, v["VmHWM:"]+0}' $S 2>/dev/null)
        CPU=$(awk '{print $14+$15}' /proc/$RP/stat 2>/dev/null)
        AV=$(awk '/^MemAvailable:/{print $2}' /proc/meminfo)
        [ $# -eq 5 ] && echo "$T	$1	$2	$3	$4	$5	$CPU	$AV" >> $OUT/mem.tsv
        if [ $# -eq 5 ] && [ $(($2 + $4)) -gt $MEMKILL_KB ]; then echo "runh: anon+shmem $(($2 + $4)) kB > $MEMKILL_KB: stop"; kill -INT $RP; fi
        if [ "${AV:-999999}" -lt $MINAVAIL_KB ]; then echo "runh: MemAvailable $AV kB < $MINAVAIL_KB: stop"; kill -INT $RP; fi
        if [ $T -ge $TO ]; then echo "runh: timeout ${TO}s: stop"; kill -INT $RP; TO=999999; fi
        sleep 5
    done
    echo "runh: runner exit $RC after $(($(date +%s) - T1)) s"
    echo "exit code $RC" >> $OUT/run.log
    case $RC in
    75) WHY="crash screen: Restart" ;;
    5)  WHY="firmware software reset" ;;
    *)  break ;;
    esac
    if [ "$CRASH_SCREEN" != 1 ]; then echo "runh: $WHY, but no crash screen session: no restart"; break; fi
    if [ $TO = 999999 ]; then echo "runh: $WHY after the session time limit: no restart"; break; fi
    set -- $RESTARTS
    if [ $# -ge $RESTART_MAX ]; then echo "runh: $WHY, but $# restarts in the last 10 min (RESTART_MAX=$RESTART_MAX): no restart"; break; fi
    echo "runh: $WHY: restarting EL71 (KaiOS stays stopped)"
    prepare_restart || break
    RESTARTS="$RESTARTS $(date +%s)"
done
exit 0
