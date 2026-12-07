# sublcd.sh OUTDIR — INJSH test of the outer-display status screen (runner/src/sublcd.c) on the Nokia 2780:
#   FB=1 EVDEV=1 INJSH=sublcd.sh tools/run-phone.sh none sublcd
# The flip stays physically open: "closed" is injected into the real hall node (event2, not grabbed by the runner),
# a volume key into soc:gpio_keys.  fb1 read-backs: OUTDIR/NN-sub.raw (128x320 RGB565, line 256) + state lines.
# Always ends with the hall node back at "open".  (TIMEOUT of run-phone.sh = sum of the sleep lines + 60.)
O=$1
B=/sys/class/leds/sublcd-backlight/brightness
F=/sys/class/graphics/fb1
st() { echo "$(date +%T) $1: bl=$(cat $B) $(cat $F/show_blank_event) pan=$(cat $F/pan) $(cat $F/msm_fb_panel_status)"; }
rb() { dd if=/dev/graphics/fb1 of=$O/$1-sub.raw bs=4096 count=20 2>/dev/null; st "read-back $1"; }
ev() { sendevent $1 1 $2 $3; sendevent $1 0 0 0; }
HALL=; VOL=
for e in /sys/class/input/event*; do
    case "$(cat $e/device/name)" in hall_sensor) HALL=/dev/input/${e##*/} ;; soc:gpio_keys) VOL=/dev/input/${e##*/} ;; esac
done
echo "hall=$HALL gpio_keys=$VOL"
getevent -pl $VOL 2>/dev/null | grep KEY_ | head
trap 'ev $HALL 249 0; st "trap: flip open"' EXIT INT TERM HUP
st start
sleep 30
ev $HALL 249 1
st "flip closed"
sleep 3
rb 01
sleep 10
st "13 s after closing (expect off)"
ev $VOL 115 1
ev $VOL 115 0
st "volume up pressed"
sleep 3
rb 02
sleep 9
st "12 s after the key (expect off)"
ev $VOL 115 1
ev $VOL 115 0
sleep 2
st "key again (expect on)"
ev $HALL 249 0
sleep 2
st "flip open (expect off)"
rb 03
sleep 2
