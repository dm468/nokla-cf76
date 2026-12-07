#!/bin/sh
# run-pc.sh SCENARIO [OUTDIR] [-- extra el71run args]: one headless runner session under qemu-arm on the PC
# (M1-T9, DESIGN §6.1).  Plays SCENARIO (scn/*.scn, see runner/include/ipc.h) inside the runner (--scn), writes
#   OUTDIR/NN-NAME.png   scenario shots          OUTDIR/last.png   last frame (≤1/s and at exit)
#   OUTDIR/run.log       runner log (+ exit code)
# and, if scn/ref has references with the same NAME, compares them (tools/scn-compare.py).
# Memory limit and a timeout are always applied (systemd-run MemoryMax, one instance at a time).
# Env: IMAGE (build/el71-native.bin)  HLE (patches/hle.tsv)  MEM (1500M)  TIMEOUT (s; default from the waits)
#      QEMU (qemu-arm)  RUNNER (runner/el71run)  IPC=PORT (also serve IpcProto on 127.0.0.1:PORT)
#      PNG_ALL=1 (every frame)  REF (scn/ref)
#      FLASH_KEEP=1: keep the flash working copy (EEPROM/FFS) of the last run; default --flash-reset, so every
#      scenario starts from the pristine image (reproducible, comparable with the pmb887x-emu reference)
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
[ $# -ge 1 ] || { sed -n '2,14p' "$0"; exit 1; }
SCN=$1; shift
case "$SCN" in /*) ;; *) [ -f "$SCN" ] || SCN="$ROOT/scn/$SCN"; [ -f "$SCN" ] || SCN="$SCN.scn" ;; esac
[ -f "$SCN" ] || { echo "no scenario $1" >&2; exit 1; }
SCN=$(cd "$(dirname "$SCN")" && pwd)/$(basename "$SCN")
NAME=$(basename "$SCN" .scn)
OUT="$ROOT/out/$NAME"
if [ $# -ge 1 ] && [ "$1" != "--" ]; then OUT=$1; shift; fi
[ $# -ge 1 ] && [ "$1" = "--" ] && shift
IMAGE=${IMAGE:-$ROOT/build/el71-native.bin}
HLE=${HLE:-$ROOT/patches/hle.tsv}
RUNNER=${RUNNER:-$ROOT/runner/el71run}
QEMU=${QEMU:-qemu-arm}
MEM=${MEM:-1500M}
REF=${REF:-$ROOT/scn/ref}
if [ -z "${TIMEOUT:-}" ]; then
    # scenario time (wait + key holds) x2 + 60 s for qemu-arm start-up and slow-down
    TIMEOUT=$(awk '{sub(/#.*/,"")} $1=="wait"{t+=$2} $1=="key"{t+=($3==""?0.5:$3+0.3)} $1=="long"{t+=1.8}
                   $1=="waitframe"{t+=($2==""?10:$2)} END{printf "%d", t*2+60}' "$SCN")
fi
for f in "$IMAGE" "$HLE" "$RUNNER"; do [ -e "$f" ] || { echo "missing $f" >&2; exit 1; }; done
if pgrep -x qemu-arm >/dev/null 2>&1 || pgrep -f 'qemu-arm .*el71run' >/dev/null 2>&1; then
    echo "warning: another qemu-arm is running (rule: one runner instance at a time)" >&2
fi
mkdir -p "$OUT"
rm -f "$OUT"/[0-9][0-9]-*.png "$OUT/last.png"
EXTRA=""
[ -n "${IPC:-}" ] && EXTRA="$EXTRA --ipc 127.0.0.1:$IPC"
[ -n "${PNG_ALL:-}" ] && EXTRA="$EXTRA --png-all"
[ -z "${FLASH_KEEP:-}" ] && EXTRA="$EXTRA --flash-reset"
echo "run-pc: $NAME, timeout ${TIMEOUT}s, MemoryMax=$MEM, out $OUT" >&2
cd "$ROOT"
# shellcheck disable=SC2086
systemd-run --user --scope -q -p MemoryMax="$MEM" timeout -s INT "$TIMEOUT" \
    "$QEMU" "$RUNNER" --image "$IMAGE" --hle "$HLE" --headless --png "$OUT" --scn "$SCN" --log "$OUT/run.log" \
    $EXTRA "$@"
RC=$?
echo "exit code $RC" >> "$OUT/run.log"
NSHOT=$(ls "$OUT"/[0-9][0-9]-*.png 2>/dev/null | wc -l)
NFRAMES=$(grep -o 'shot .* (\([0-9]*\) frames' "$OUT/run.log" | tail -1 | sed 's/.*(\([0-9]*\) frames/\1/')
echo "run-pc: exit $RC, $NSHOT shots, frames at last shot: ${NFRAMES:-?}; log $OUT/run.log" >&2
[ $RC -eq 124 ] || [ $RC -eq 130 ] && echo "run-pc: TIMEOUT (scenario did not finish in ${TIMEOUT}s)" >&2
grep -E ' (E|W) (scn|ipc) ' "$OUT/run.log" | head -5 >&2
CMP=0
if [ "$NSHOT" -gt 0 ] && [ -d "$REF" ]; then
    python3 "$ROOT/tools/scn-compare.py" "$OUT" "$REF"; CMP=$?
fi
[ $RC -eq 0 ] && exit $CMP
exit $RC
