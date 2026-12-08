# sublcd-mirror.sh OUTDIR — INJSH test of the outer display's mirror mode (runner/src/sublcd.c; STATUS.md 2026-12-08
# «внешний экран = экран EL71»):  FB=1 EVDEV=1 INJSH=sublcd-mirror.sh TIMEOUT=150 tools/run-phone.sh none sublcd-mirror
# needs /data/local/tmp/el71speed/fbspeed (tools/phone/fbspeed.c).  The flip stays physically open: closed/open is
# injected into the hall node, a volume key into soc:gpio_keys.  Cycle 1: closed 14 s (lit 10 s, then dark), volume
# key (lit again 10 s, dark), another key, open; cycles 2..6 3 s each.  fb1 read-backs OUTDIR/subNN.raw (128x320, both buffers; subNN.txt = yoffset),
# fb0 read-backs after each open OUTDIR/mainNN.raw; light state lines; dmesg -w -> OUTDIR/dmesg.txt.  Ends open.
O=$1
FS=/data/local/tmp/el71speed/fbspeed
B=/sys/class/leds/sublcd-backlight/brightness
F=/sys/class/graphics/fb1
HALL=; VOL=
for e in /sys/class/input/event*; do
    case "$(cat $e/device/name)" in hall_sensor) HALL=/dev/input/${e##*/} ;; soc:gpio_keys) VOL=/dev/input/${e##*/} ;; esac
done
ev() { sendevent $1 1 $2 $3; sendevent $1 0 0 0; }
st() { echo "$(date +%T) $1: sub-bl=$(cat $B) main-bl=$(cat /sys/class/leds/lcd-backlight/brightness) fb1 $(cat $F/show_blank_event)"; }
n=0; m=0
rb1() { n=$((n + 1)); N=$(printf %02d $n); $FS dump $O/sub$N.raw /dev/graphics/fb1 > $O/sub$N.txt; st "fb1 read-back sub$N ($1, $(cat $O/sub$N.txt))"; }
rb0() { m=$((m + 1)); N=$(printf %02d $m); $FS dump $O/main$N.raw; st "fb0 read-back main$N ($1)"; }
T0=$(cut -d' ' -f1 /proc/uptime)
dmesg -w > $O/dmesg.txt 2>&1 &
DM=$!
trap 'ev $HALL 249 0; sleep 1; kill $DM' EXIT INT TERM HUP
echo "hall=$HALL gpio_keys=$VOL"
sleep 35
rb0 "before"
echo "$(date +%T) cycle 1 close (long)"; ev $HALL 249 1
for t in 1 2 3 4 5 6 7; do sleep 2; st "closed $((t * 2)) s"; [ $t = 1 ] && rb1 "closed 2 s"; done
ev $VOL 115 1; ev $VOL 115 0; echo "$(date +%T) volume up"
for t in 1 2 3 4 5 6; do sleep 2; st "after key $((t * 2)) s"; [ $t = 1 ] && rb1 "after volume key 2 s"; done
ev $VOL 115 1; ev $VOL 115 0; echo "$(date +%T) volume up again (screen dark)"
sleep 2; st "after 2nd key 2 s"; rb1 "after 2nd key 2 s"
ev $HALL 249 0; echo "$(date +%T) cycle 1 open"
sleep 3; st "open 3 s"; rb0 "after open 1"
for k in 2 3 4 5 6; do
    echo "$(date +%T) cycle $k close"; ev $HALL 249 1
    sleep 3; rb1 "cycle $k closed 3 s"
    ev $HALL 249 0; echo "$(date +%T) cycle $k open"
    sleep 3; st "open"; rb0 "after open $k"
done
sleep 2
awk -v t0=$T0 '{ t = substr($1, 2) + 0 } t > t0 && /esd happend/ { e++ } t > t0 && /ESD thread starting/ { s++ }
    t > t0 && /wait panel TE time out|SPI transfer timeout|atomic pre commit failed/ { x++ }
    END { printf "ESD thread starts %d, false panel resets %d, commit/TE errors %d\n", s, e, x }' $O/dmesg.txt
