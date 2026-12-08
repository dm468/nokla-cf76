#!/bin/sh
# run-phone.sh SCENARIO [NAME] [-- extra el71run args]: headless el71run session on the Nokia 2780 (M2-T1, DESIGN §6.2).
# Delivers runner/el71run, build/el71-native.bin (only if its md5 differs; 64 MB), patches.bin, the ESN file,
# patches/hle.tsv, scn/*.scn and tools/phone/runh.sh to /data/local/tmp/el71n/, runs runh.sh there (KaiOS keeps
# running; trap/watchdog/memory guard in runh.sh), pulls /data/local/tmp/el71n/out/NAME -> out/phone-NAME/ and
# compares the shots with scn/ref (tools/scn-compare.py).  The image contains the user's IMEI/ESN: it goes only to
# the user's own phone.
# Env: ADB_SERIAL (default: the first adb device), ADB_WIFI (host:5555, tried as well)  TIMEOUT (s; default from the waits)
#      RUNNER (binary to push; default runner/el71run — a frozen copy keeps parallel rebuilds out of the run)
#      FLASH_KEEP=1 (keep the working copy; default --flash-reset)  OOM_ADJ  MEMKILL_KB  (passed to runh.sh)
#      FB=1: screen session (M2-T4): runh.sh stops b2g + composer, runs the runner with --fb $FB_ARGS, reads fb0 back
#      after every shot (NN-fb.raw) and restarts KaiOS; it runs detached (the restart drops USB adb), this script
#      polls for "runh: restored" over USB or Wi-Fi adb, then compares the read-backs (tools/fb-compare.py).
#      SND=1: EL71 sound on the Nokia speaker (runh.sh: tools/phone/snd.sh on/off around the run, runner --snd alsa).
#      EVDEV=1|nograb, INJ=FILE.inj (scn/, played by tools/phone/evinj), INJSH=FILE.sh (scn/): M2-T5, see runh.sh;
#      SCENARIO "none" = runner without --scn (TIMEOUT then comes from the waits of INJ / INJSH).
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
[ $# -ge 1 ] || { sed -n '2,10p' "$0"; exit 1; }
SCN=$1; shift
INJF=; [ -n "${INJ:-}" ] && INJF=$ROOT/scn/$INJ; [ -n "${INJSH:-}" ] && INJF=$ROOT/scn/$INJSH
if [ "$SCN" = none ]; then
    [ -n "$INJF" ] || { echo "SCENARIO none needs INJ or INJSH" >&2; exit 1; }
    SCN=$INJF; NONE=1
else NONE=; fi
case "$SCN" in /*) ;; *) [ -f "$SCN" ] || SCN="$ROOT/scn/$SCN"; [ -f "$SCN" ] || SCN="$SCN.scn" ;; esac
[ -f "$SCN" ] || { echo "no scenario $1" >&2; exit 1; }
NAME=$(basename "$SCN" .scn); NAME=${NAME%.inj}; NAME=${NAME%.sh}
if [ $# -ge 1 ] && [ "$1" != "--" ]; then NAME=$1; shift; fi
[ $# -ge 1 ] && [ "$1" = "--" ] && shift
D=/data/local/tmp/el71n
pick() {   # choose a reachable adb transport: USB first, then Wi-Fi
    for S in ${ADB_SERIAL:-$(adb devices | awk 'NR>1 && $2=="device"{print $1; exit}')} ${ADB_WIFI:-}; do
        case $S in *:*) adb connect $S >/dev/null 2>&1 ;; esac
        [ "$(adb -s $S get-state 2>/dev/null)" = device ] && { A="adb -s $S"; return 0; }
    done
    return 1
}
pick || { echo "phone not reachable" >&2; exit 1; }
IMGDIR=${IMGDIR:-$ROOT/build}   # another mkimage --out-dir (e.g. a netfw debug build)
IMG=$IMGDIR/el71-native.bin
ESN=$ROOT/../fwsrc/emu/el71-23oct-noelfpack.bin.esn
[ -f "$IMG.esn" ] && ESN=$IMG.esn
if [ -z "${TIMEOUT:-}" ]; then
    TIMEOUT=$(awk '{sub(/#.*/,"")} $1=="wait"{t+=$2} $1=="key"{t+=($3==""?0.5:$3+0.3)} $1=="long"{t+=1.8}
                   $1=="waitframe"{t+=($2==""?10:$2)} $1=="sleep"{t+=$2} $1=="waitexit"{t+=$2} END{printf "%d", t+60}' "$SCN")
fi
$A shell "mkdir -p $D/img $D/scn $D/out" || exit 1
L=$(md5sum < "$IMG" | cut -c1-32)
R=$($A shell "md5sum $D/img/el71-native.bin 2>/dev/null" | cut -c1-32)
if [ "$L" != "$R" ]; then
    echo "run-phone: pushing image (64 MB)" >&2
    $A push "$IMG" $D/img/el71-native.bin >/dev/null || exit 1
fi
$A push "$IMGDIR/patches.bin" $D/img/patches.bin >/dev/null &&
$A push "$ESN" $D/img/el71-native.bin.esn >/dev/null &&
$A push "${RUNNER:-$ROOT/runner/el71run}" $D/el71run >/dev/null &&
$A push "${HLETSV:-$ROOT/patches/hle.tsv}" $D/hle.tsv >/dev/null &&   # HLETSV: the hle.tsv the image was built with
$A push "$SCN" $D/scn/ >/dev/null &&
$A push "$ROOT/tools/phone/runh.sh" $D/runh.sh >/dev/null &&
$A push "$ROOT/tools/phone/wd.sh" $D/wd.sh >/dev/null &&
$A push "$ROOT/tools/phone/snd.sh" $D/snd.sh >/dev/null &&
$A push "$ROOT/runner/evinj" $D/evinj >/dev/null || exit 1
[ -n "$INJF" ] && { $A push "$INJF" $D/scn/ >/dev/null || exit 1; }
$A shell "chmod 755 $D/el71run $D/runh.sh $D/evinj" || exit 1
RSCN=$(basename "$SCN"); [ -n "$NONE" ] && RSCN=none
EXTRA=""
[ -z "${FLASH_KEEP:-}" ] && EXTRA="--flash-reset"
echo "run-phone: $NAME on $S, timeout ${TIMEOUT}s" >&2
ENVS="OOM_ADJ=${OOM_ADJ:-0} MEMKILL_KB=${MEMKILL_KB:-61440} EVDEV=${EVDEV:-0} SND=${SND:-0} MIC=${MIC:-0} INJ=${INJ:-} INJSH=${INJSH:-}"
[ -n "${EL71_BT:-}" ] && ENVS="$ENVS EL71_BT=$EL71_BT EL71_BT_LOG=${EL71_BT_LOG:-0}"   # Bluetooth bridge (dev/btuart.c)
for v in EL71_CABLE_FASTRATE EL71_CABLE_RXBATCH EL71_CABLE_TMO EL71_CABLE_TXBURST EL71_CABLE_TXRATE EL71_CABLE_TXKICK EL71_SUBLCD EL71_SUBLCD_SEC EL71_SUBLCD_ROT EL71_SUBLCD_BL EL71_SUBLCD_FPS EL71_SUBLCD_BENCH EL71_SUBLCD_MON EL71_SUBLCD_MON_BL EL71_CAM EL71_CAM_ROT EL71_CAM_SRC EL71_CAM_STILL EL71_CAM_FPS EL71_CAM_LOG EL71_CABLE EL71_CABLE_PLUG EL71_DSP_PROF EL71_DSP_MHZ EL71_DSP_WAV EL71_DSP_JIT EL71_DSP_JIT_NONATIVE EL71_DSP_JIT_MAP EL71_DSP_JIT_CHAIN EL71_PROF_TOP EL71_JVM_STAT EL71_GBS_CENSUS EL71_PROF_LR EL71_NET EL71_NET_DNS EL71_NET_LOG EL71_NET_REDIR EL71_BT_ADDR; do   # camera (dev/camera.c), cable, net (hostnet.c)
    eval "x=\${$v:-}"; [ -n "$x" ] && ENVS="$ENVS $v=$x"
done
if [ "${FB:-0}" = 1 ]; then
    $A shell "rm -f $D/out/$NAME/wrapper.log; $ENVS FB=1 FB_ARGS='${FB_ARGS:-}' setsid nohup sh $D/runh.sh $NAME \
      $RSCN $TIMEOUT $EXTRA $* </dev/null >/dev/null 2>&1 &"
    T0=$(date +%s); DONE=
    while [ $(($(date +%s) - T0)) -lt $((TIMEOUT + 240)) ]; do
        sleep 10
        pick || { echo "run-phone: adb not reachable ($(($(date +%s) - T0)) s)" >&2; continue; }
        $A shell "grep -q 'runh: restored' $D/out/$NAME/wrapper.log 2>/dev/null" && { DONE=1; break; }
    done
    [ -n "$DONE" ] || echo "run-phone: no 'runh: restored' after $((TIMEOUT + 240)) s" >&2
    sleep 5; pick || { echo "run-phone: adb lost" >&2; exit 1; }
else
    $A shell "$ENVS sh $D/runh.sh $NAME $RSCN $TIMEOUT $EXTRA $*"
fi
OUT=$ROOT/out/phone-$NAME
rm -rf "$OUT"; mkdir -p "$OUT"
$A pull $D/out/$NAME/. "$OUT/" >/dev/null || { $A get-state >/dev/null 2>&1 || echo "run-phone: adb lost" >&2; exit 1; }
cat "$OUT/wrapper.log" >&2
echo "run-phone: b2g=$($A shell getprop init.svc.b2g)" >&2
grep -E 'STOP:|seccomp|svc 3 \(firmware|exit code' "$OUT/run.log" >&2
RC=$(sed -n 's/^exit code //p' "$OUT/run.log" | tail -1)
CMP=0
ls "$OUT"/[0-9][0-9]-*.raw >/dev/null 2>&1 && python3 "$ROOT/tools/raw2png.py" "$OUT"
[ -f "$OUT/evinj.log" ] && grep -E 'waitexit|done' "$OUT/evinj.log" >&2
grep -E 'evdev|slider' "$OUT/run.log" | grep -v ' D ' | tail -20 >&2
ls "$OUT"/[0-9][0-9]-*.png >/dev/null 2>&1 && { python3 "$ROOT/tools/scn-compare.py" "$OUT" "$ROOT/scn/ref"; CMP=$?; }
ls "$OUT"/[0-9][0-9]-fb.raw >/dev/null 2>&1 && { python3 "$ROOT/tools/fb-compare.py" "$OUT" || CMP=1; }
grep -E ' [IWE] fb  ' "$OUT/run.log" >&2
[ "${RC:-1}" = 0 ] && exit $CMP
exit "${RC:-1}"
