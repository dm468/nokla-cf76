#!/system/bin/sh
# sd.sh info|dev|release OUTDIR|giveback OUTDIR [WAIT_S] — the Nokia's own microSD as EL71's memory card 4:\ in raw
# passthrough (el71.sh card source sd; runner --mmc /dev/block/mmcblkN, dev/mmc.c opens it O_EXCL|O_DIRECT).
#   moveshots overlay shots/videos left on the Nokia (/data/media/0/EL71: only when the runner could not write them onto
#             the card itself - no card, EL71_MMC_FS=0) onto the mounted microSD, into the folders the overlay uses
#             directly (Pictures, Videos: what EL71 shows); record in out/moved.txt
#   info      one line: sd=0 | sd=1 dev=/dev/block/mmcblk1 mb=960 mounted=0|1 vols=public:179,65 fs=vfat
#   dev       the whole-card block device of the SD slot (sysfs type SD), nothing when no card
#   release   KaiOS must not have the card mounted while EL71 uses it: every vold volume of the card is unmounted
#             through vold's binder (IVold.unmount = transaction 15, Android 10 / KaiOS 3: vdc has no volume
#             commands any more).  Call it with b2g STOPPED: its AutoMounter mounts an idle card again at once.
#             The volumes are written to OUTDIR/sd.held (for giveback).  Exit 1 if anything stays mounted.
#   giveback  after EL71: if OUTDIR/sd.held exists, wait up to WAIT_S (default 60) for b2g's AutoMounter to mount the
#             card again by itself; else mount it through vold (IVold.mount = 14, flags 1 = primary as KaiOS
#             mounts it, user 0).  Removes sd.held.  Safe to call more than once.
# Log lines go to stdout ("sd: ...").
sd_dev() {
    for b in /sys/block/mmcblk*; do
        [ "$(cat $b/device/type 2>/dev/null)" = SD ] && [ -e /dev/block/${b##*/} ] && { echo /dev/block/${b##*/}; return; }
    done
}
# maj:min of the disk and its partitions, as "M,m" (vold's volume ids are public:M,m)
sd_nums() {
    N=${1##*/}
    for f in /sys/block/$N/dev /sys/block/$N/${N}p*/dev; do [ -f $f ] && tr ':' ',' < $f; done
}
# mounted vold volumes of the card (public:M,m), one per line; non-vold mounts of the card as raw:DEV
sd_mounted() {
    NUMS=$(sd_nums $1)
    N=${1##*/}
    awk '{ print $1 }' /proc/mounts | sort -u | while read -r s; do
        case "$s" in
        /dev/block/vold/public:*)
            v=${s#/dev/block/vold/}
            for n in $NUMS; do [ "$v" = "public:$n" ] && echo "$v"; done ;;
        /dev/block/$N|/dev/block/${N}p*) echo "raw:$s" ;;
        esac
    done
}
cmd=${1:-info}
# overlay screenshots/videos (runner rsvc_ovl) go straight onto the card (4:\Pictures, 4:\Videos) in FS mode; only
# without that (no card, EL71_MMC_FS=0) they stay in internal storage /data/media/0/EL71: when the Nokia's microSD is
# mounted in KaiOS again, move them onto it (MP/Pictures, MP/Videos).
# Each move that moved something appends "t=EPOCH n=N shots=S videos=V" to OUT/moved.txt (OUT = out/ next to this
# script; last 20 lines kept): the KaiOS app EL71 reads it (el71.sh card moved) and shows a notification.
case "$0" in */*) MOVED_LOG=${0%/*}/out/moved.txt ;; *) MOVED_LOG=./out/moved.txt ;; esac
move_shots() {
    [ -n "$DEV" ] || return 0
    NS=0; NV=0
    for v in $(sd_mounted $DEV); do
        case "$v" in public:*) ;; *) continue ;; esac
        MP=$(awk -v s="/dev/block/vold/$v" '$1 == s && $2 ~ "^/mnt/media_rw/" { print $2; exit }' /proc/mounts)
        [ -n "$MP" ] && [ -d "$MP" ] || continue
        for sub in Screenshots Videos; do
            SRC=/data/media/0/EL71/$sub
            [ -d $SRC ] || continue
            DST=$MP/Pictures; [ $sub = Videos ] && DST=$MP/Videos
            for f in $SRC/EL71_*; do
                [ -f "$f" ] || continue
                mkdir -p "$DST" && cp "$f" "$DST/" && cmp -s "$f" "$DST/${f##*/}" &&
                    rm -f "$f" && echo "sd: moved ${f##*/} -> $DST" &&
                    if [ $sub = Videos ]; then NV=$((NV + 1)); else NS=$((NS + 1)); fi
            done
        done
        sync
        break
    done
    if [ $((NS + NV)) -gt 0 ]; then
        mkdir -p "${MOVED_LOG%/*}"
        { tail -19 "$MOVED_LOG" 2>/dev/null; echo "t=$(date +%s) n=$((NS + NV)) shots=$NS videos=$NV"; } > "$MOVED_LOG.new" &&
            mv -f "$MOVED_LOG.new" "$MOVED_LOG"
        echo "sd: $((NS + NV)) files moved to the microSD (Pictures, Videos)"
    fi
}

DEV=$(sd_dev)
case "$cmd" in
dev) [ -n "$DEV" ] && echo $DEV ;;
info)
    if [ -z "$DEV" ]; then echo "sd=0"; exit 0; fi
    MB=$(( $(cat /sys/block/${DEV##*/}/size) / 2048 ))
    M=$(sd_mounted $DEV | tr '\n' ' '); M=${M% }
    FS=-; for v in $M; do FS=$(awk -v s="/dev/block/vold/$v" '$1 == s { print $3; exit }' /proc/mounts); [ -n "$FS" ] && break; done
    if [ -n "$M" ]; then echo "sd=1 dev=$DEV mb=$MB mounted=1 vols=${M// /+} fs=${FS:--}"
    else echo "sd=1 dev=$DEV mb=$MB mounted=0 vols=- fs=-"; fi
    ;;
release)
    OUT=${2:?outdir}
    [ -n "$DEV" ] || { echo "sd: no SD card in the Nokia"; exit 1; }
    rm -f $OUT/sd.held
    M=$(sd_mounted $DEV)
    for v in $M; do
        case "$v" in
        raw:*) echo "sd: ${v#raw:} mounted outside vold: not touched"; exit 1 ;;
        esac
        echo "$v" >> $OUT/sd.held
        R=$(service call vold 15 s16 "$v" 2>&1)
        echo "sd: vold unmount $v: $R"
    done
    for i in 1 2 3 4 5 6 7 8 9 10; do
        [ -z "$(sd_mounted $DEV)" ] && break
        sleep 1
    done
    LEFT=$(sd_mounted $DEV | tr '\n' ' ')
    if [ -n "$LEFT" ]; then echo "sd: still mounted: $LEFT"; exit 1; fi
    [ -f $OUT/sd.held ] || echo "-" > $OUT/sd.held      # was not mounted: giveback mounts nothing itself
    echo "sd: $DEV released ($(tr '\n' ' ' < $OUT/sd.held))"
    ;;
giveback)
    OUT=${2:?outdir}; W=${3:-60}
    [ -f $OUT/sd.held ] || exit 0
    # 4:\ in Linux file mode (runner dev/mmc_fs.c, EL71_MMC_FS=1): the runner's helper "el71-sdfs" holds the card's
    # vfat in its own mount namespace; it syncs and unmounts when the runner is gone.  Wait for it (<= 30 s) first.
    i=0
    while [ $i -lt 30 ] && grep -qx el71-sdfs /proc/[0-9]*/comm 2>/dev/null; do sleep 1; i=$((i + 1)); done
    grep -qx el71-sdfs /proc/[0-9]*/comm 2>/dev/null && echo "sd: helper el71-sdfs still running after 30 s"
    if [ -z "$DEV" ]; then echo "sd: card gone, nothing to mount"; rm -f $OUT/sd.held; exit 0; fi
    for v in $(cat $OUT/sd.held); do
        [ "$v" = - ] && continue
        i=0
        while [ $i -lt $W ]; do
            sd_mounted $DEV | grep -qx "$v" && break
            [ "$(getprop init.svc.b2g)" = running ] || break    # no AutoMounter: mount it ourselves now
            sleep 1; i=$((i + 1))
        done
        if sd_mounted $DEV | grep -qx "$v"; then echo "sd: $v mounted again (KaiOS)"; continue; fi
        R=$(service call vold 14 s16 "$v" i32 1 i32 0 2>&1)
        sleep 2
        if sd_mounted $DEV | grep -qx "$v"; then echo "sd: $v mounted again (vold mount)"; else echo "sd: $v NOT mounted: $R"; fi
    done
    rm -f $OUT/sd.held
    move_shots
    ;;
moveshots) move_shots ;;
*) sed -n '2,15p' $0; exit 1 ;;
esac
