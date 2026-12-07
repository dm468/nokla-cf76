# fbflicker.sh OUTDIR — INJSH test of the screen flicker fix (fb.c fb_reopen; STATUS.md 2026-12-07 «мерцание»):
#   FB=1 EVDEV=1 INJSH=fbflicker.sh tools/run-phone.sh none fbflicker
# Flip close/open injected into the real hall node (event2; the flip stays physically open), then SPI load as from an
# animating EL71 screen: /data/local/tmp/el71flk/panloop (second fd on fb0, FBIOPAN of the runner's own frame at 12 Hz,
# nothing visible changes; skipped if absent).  dmesg -w -> OUTDIR/dmesg.txt: count "check_dsi_ctrl_status" (kernel
# panel ESD check, must stay 0) and "found the esd happend" (false panel resets = the flicker).  Ends with the flip open.
O=$1
PL=/data/local/tmp/el71flk/panloop
HALL=
for e in /sys/class/input/event*; do [ "$(cat $e/device/name)" = hall_sensor ] && HALL=/dev/input/${e##*/}; done
ev() { sendevent $HALL 1 249 $1; sendevent $HALL 0 0 0; }
T0=$(cut -d' ' -f1 /proc/uptime)   # dmesg -w starts with the old ring buffer: count only lines after T0
dmesg -w > $O/dmesg.txt 2>&1 &
DM=$!
trap 'ev 0; kill $DM' EXIT INT TERM HUP
sleep 25
for k in 1 2; do
    echo "$(date +%T) flip close"; ev 1; sleep 4
    echo "$(date +%T) flip open"; ev 0; sleep 3
    [ -x $PL ] && $PL 60 12
done
sleep 5
awk -v t0=$T0 '{ t = substr($1, 2) + 0 } t > t0 && /check_dsi_ctrl_status: \+/ { c++ } t > t0 && /esd happend/ { e++ }
    t > t0 && /ESD thread starting/ { s++ } END { printf "ESD thread starts %d, ESD checks %d, false panel resets %d\n", s, c, e }' $O/dmesg.txt
