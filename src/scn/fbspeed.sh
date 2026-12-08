# fbspeed.sh OUTDIR — INJSH check of the MSMFB_ATOMIC_COMMIT screen path (fb.c; STATUS.md 2026-12-08 «скорость экрана»):
#   FB=1 EVDEV=1 INJSH=fbspeed.sh TIMEOUT=110 tools/run-phone.sh none fbspeed
# needs /data/local/tmp/el71speed/fbspeed (tools/phone/fbspeed.c).  fb0 read-backs (mmap) OUTDIR/rbNN.raw before and
# after flip close/open cycles injected into the hall node (the flip stays physically open); dmesg -w -> OUTDIR/dmesg.txt
# (ESD thread / false resets must stay 0).  Ends with the flip open.
O=$1
FS=/data/local/tmp/el71speed/fbspeed
HALL=
for e in /sys/class/input/event*; do [ "$(cat $e/device/name)" = hall_sensor ] && HALL=/dev/input/${e##*/}; done
ev() { sendevent $HALL 1 249 $1; sendevent $HALL 0 0 0; }
T0=$(cut -d' ' -f1 /proc/uptime)
dmesg -w > $O/dmesg.txt 2>&1 &
DM=$!
trap 'ev 0; sleep 1; kill $DM' EXIT INT TERM HUP
sleep 30
n=0
rb() { n=$((n + 1)); $FS dump $O/rb$(printf %02d $n).raw; echo "$(date +%T) read-back rb$(printf %02d $n) $1"; }
rb idle; sleep 3; rb idle
for k in 1 2 3 4 5; do
    echo "$(date +%T) cycle $k close"; ev 1; sleep 3
    echo "$(date +%T) closed: fb1 $(cat /sys/class/graphics/fb1/show_blank_event) sublcd-bl=$(cat /sys/class/leds/sublcd-backlight/brightness)"
    ev 0; sleep 3; rb "after open $k"
done
sleep 2
awk -v t0=$T0 '{ t = substr($1, 2) + 0 } t > t0 && /esd happend/ { e++ } t > t0 && /ESD thread starting/ { s++ }
    t > t0 && /wait panel TE time out|SPI transfer timeout|atomic pre commit failed/ { x++ }
    END { printf "ESD thread starts %d, false panel resets %d, commit/TE errors %d\n", s, e, x }' $O/dmesg.txt
