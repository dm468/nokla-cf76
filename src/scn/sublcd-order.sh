# sublcd-order.sh OUTDIR — INJSH test: order of the two panels' power transitions (fb.h fb_outer_begin; STATUS.md
# «внешний экран бежевый»).  FB=1 EVDEV=1 INJSH=sublcd-order.sh tools/run-phone.sh none sublcd-order
# 10 flip close/open cycles injected into the hall node; dmesg -w -> OUTDIR/dmesg.txt; fb1 state per cycle.
# Wait 75 s (sleeps) -> TIMEOUT 135.  Ends with the flip open.
O=$1
F=/sys/class/graphics/fb1
HALL=
for e in /sys/class/input/event*; do [ "$(cat $e/device/name)" = hall_sensor ] && HALL=/dev/input/${e##*/}; done
ev() { sendevent $HALL 1 249 $1; sendevent $HALL 0 0 0; }
dmesg -w > $O/dmesg.txt 2>&1 &
DM=$!
trap 'ev 0; sleep 1; kill $DM' EXIT INT TERM HUP
sleep 25
for k in 1 2 3 4 5 6 7 8 9 10; do
    echo "$(date +%T) cycle $k close"; ev 1; sleep 2.5
    echo "$(date +%T) closed: $(cat $F/show_blank_event) $(cat $F/msm_fb_panel_status) bl=$(cat /sys/class/leds/sublcd-backlight/brightness)"
    ev 0; sleep 2.5
done
sleep 2
