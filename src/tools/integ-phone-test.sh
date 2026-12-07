#!/bin/sh
# integ-phone-test.sh INJ OUTNAME [MAX_S] — INTEGRATION run (copy of m2l-phone-test.sh, longer) on the phone (run under flock .phone.lock):
# start the evinj test keyboard with scn/INJ (waits for the runner log), then start EL71 mode EXACTLY as the KaiOS
# app does (the api-daemon service El71 runs this line through su; el71d is gone), wait until KaiOS is back (the scenario switches EL71
# off with the red key), pull logs + fb0 read-backs to out/phone-OUTNAME/.
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
INJ=$1; NAME=$2; MAXS=${3:-400}
P=/data/local/el71n
A="adb ${ADB_SERIAL:+-s $ADB_SERIAL}"
pick() {
    for S in ${ADB_SERIAL:-$(adb devices 2>/dev/null | awk 'NR>1 && $2=="device" {print $1; exit}')} ${ADB_WIFI:-}; do
        case $S in *:*) adb connect $S >/dev/null 2>&1 ;; esac
        [ "$(adb -s $S get-state 2>/dev/null)" = device ] && { A="adb -s $S"; return 0; }
    done
    return 1
}
pick || exit 1
$A push "$ROOT/scn/$INJ" /data/local/tmp/el71n/scn/$INJ >/dev/null || exit 1
R=$($A shell "rm -rf $P/out/$NAME; mkdir -p $P/out/$NAME; rm -f $P/out/el71/run.log $P/out/el71/wrapper.log
  setsid nohup /data/local/tmp/el71n/evinj -w $P/out/el71/run.log /data/local/tmp/el71n/scn/$INJ $P/out/$NAME \
    </dev/null >$P/out/$NAME/evinj.log 2>&1 &
  sleep 1; su -c \"echo \\\"\\\$(date '+%F %T') svc start\\\" >> $P/out/el71/svc.log; setsid nohup sh $P/el71.sh start </dev/null >>$P/out/el71/svc.log 2>&1 & echo ok\"")
echo "start (as service El71): $R"
case "$R" in *ok*) ;; *) $A shell "pkill -x evinj"; echo "start failed" >&2; exit 1 ;; esac
T0=$(date +%s)
sleep 20
while [ $(($(date +%s) - T0)) -lt $MAXS ]; do
    sleep 5
    pick || continue
    if $A shell "grep -q 'runh: restored' $P/out/el71/wrapper.log 2>/dev/null"; then break; fi
done
sleep 3
pick
if ! $A shell "grep -q 'runh: restored' $P/out/el71/wrapper.log 2>/dev/null"; then
    echo "EL71 did not exit by itself within ${MAXS} s: el71.sh stop" >&2
    $A shell "setsid nohup sh $P/el71.sh stop </dev/null >/dev/null 2>&1 &"
    for i in $(seq 1 24); do sleep 5; pick || continue
        $A shell "grep -q 'runh: restored' $P/out/el71/wrapper.log 2>/dev/null" && break; done
fi
$A shell "pkill -x evinj"
mkdir -p "$ROOT/out/phone-$NAME"
$A pull $P/out/$NAME/. "$ROOT/out/phone-$NAME/" >/dev/null
$A pull $P/out/el71/run.log "$ROOT/out/phone-$NAME/run.log" >/dev/null
$A pull $P/out/el71/wrapper.log "$ROOT/out/phone-$NAME/wrapper.log" >/dev/null
$A pull $P/out/el71/mem.tsv "$ROOT/out/phone-$NAME/mem.tsv" >/dev/null
python3 "$ROOT/tools/raw2png.py" "$ROOT/out/phone-$NAME" >/dev/null 2>&1
echo "== $NAME: $(($(date +%s) - T0)) s"
cat "$ROOT/out/phone-$NAME/evinj.log" | tail -8
grep -E 'runh: (runner exit|restored)' "$ROOT/out/phone-$NAME/wrapper.log"
grep -E ' power |flash  *working copy|exit code' "$ROOT/out/phone-$NAME/run.log"
echo "b2g=$($A shell getprop init.svc.b2g)"
