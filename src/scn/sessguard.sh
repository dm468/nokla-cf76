# sessguard.sh OUTDIR — INJSH test: another session's watchdog / "el71.sh stop" must not kill this runner or start
# KaiOS under it (STATUS.md 2026-12-07 «мерцание»):  FB=1 INJSH=sessguard.sh tools/run-phone.sh none sessguard
# Needs /data/local/tmp/el71flk/el71.sh (copy of tools/phone/el71.sh).  Writes the state lines to OUTDIR/guard.txt.
O=$1
W=/data/local/tmp/el71wdt
st() { echo "$(date +%T) $1: el71run=$(pgrep -x el71run | tr '\n' ' ') b2g=$(getprop init.svc.b2g) hwc=$(getprop init.svc.vendor.hwcomposer-2-1)"; }
sleep 20
st start
# a stale watchdog of another (finished/killed) session: its runner pid is long gone
mkdir -p $W/out/stale; echo 99999 > $W/out/stale/runner.pid
EL71N_DIR=$W sh /data/local/tmp/el71n/wd.sh stale 3
st "after the stale watchdog"
cat $W/watchdog.log
# "el71.sh stop" (EL71 mode) while this test session runs: must leave it alone
sh /data/local/tmp/el71flk/el71.sh stop
st "after el71.sh stop"
rm -rf $W
sleep 5
st end
