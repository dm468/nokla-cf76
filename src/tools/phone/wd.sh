#!/system/bin/sh
# wd.sh NAME SECONDS — detached watchdog of runh.sh (own script + own session: verified on the phone that a
# `nohup sh -c` child of runh.sh dies with it under `pkill -f runh.sh`, while this survives).  After SECONDS it
# kills the leftover el71run of this session (out/NAME/runner.pid) and, unless another el71run session runs, makes sure KaiOS
# runs again (composer, then b2g).  runh.sh kills it on a normal end.
D=${EL71N_DIR:-/data/local/tmp/el71n}   # M2-L: EL71 mode runs from /data/local/el71n
sleep $2
# only the runner of THIS session (runh.sh writes out/NAME/runner.pid); never pkill: another session (the user's EL71
# mode or another test) must survive, and KaiOS must not be started under it
PF=$D/out/$1/runner.pid
RP=$(cat $PF 2>/dev/null)
KIDS=
if [ -n "$RP" ] && [ "$(cat /proc/$RP/comm 2>/dev/null)" = el71run ]; then
    KIDS=$(pgrep -P $RP -x el71run)   # its forked helpers (camera launcher), before they are re-parented
    kill -9 $RP && echo "$(date) watchdog: killed el71run $RP ($1)" >> $D/watchdog.log
    for k in $KIDS; do kill -9 $k; done
    sleep 1
fi
rm -f $PF
OTHER=
for p in $(pgrep -x el71run); do
    case " $KIDS " in *" $p "*) continue ;; esac
    [ "$(cat /proc/$(awk '{ print $4 }' /proc/$p/stat)/comm 2>/dev/null)" != el71run ] && OTHER="$OTHER $p"
done
# raw microSD of this session (el71.sh card source sd): give it back to KaiOS (vold mount; b2g down here)
if [ -n "$OTHER" ]; then
    [ -f $D/out/$1/sd.held ] && sh $D/sd.sh giveback $D/out/$1 >> $D/watchdog.log 2>&1
    echo "$(date) watchdog: other el71run session$OTHER running: KaiOS left alone ($1)" >> $D/watchdog.log; exit 0
fi
echo 0 > /sys/class/leds/flashlight/brightness 2>/dev/null   # EL71 torch/flash LED of the killed runner
pkill -9 -x evinj    # M2-T5 uinput test device: gone before KaiOS starts
L=$D/out/$1/evinj.log
if [ -f $L ] && grep 'nodekey /dev/input/event2' $L | tail -1 | grep -q ' 249 1 ('; then
    sendevent /dev/input/event2 1 249 0; sendevent /dev/input/event2 0 0 0
    echo "$(date) watchdog: flip state put back to open ($1)" >> $D/watchdog.log
fi
# GPU helper (tuxracer port/gpu) gone before the composer / b2g start
for g in $(pgrep -x gpugl); do kill -9 $g; done
for i in 1 2 3 4 5 6 7 8 9 10; do pgrep -x gpugl >/dev/null || break; sleep 0.2; done
[ "$(getprop init.svc.vendor.hwcomposer-2-1)" = running ] || { start vendor.hwcomposer-2-1; sleep 1; }
[ "$(getprop init.svc.b2g)" = running ] || { start b2g; echo "$(date) watchdog: started b2g ($1)" >> $D/watchdog.log; }
# raw microSD of this session: b2g's AutoMounter mounts it, else sd.sh through vold
[ -f $D/out/$1/sd.held ] && sh $D/sd.sh giveback $D/out/$1 >> $D/watchdog.log 2>&1
