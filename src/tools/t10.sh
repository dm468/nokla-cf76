#!/bin/sh
# t10.sh: M1-T10 acceptance run.  One runner (tools/run-pc.sh scn/t10.scn, IPC on 127.0.0.1:$PORT) + the IPC
# client scn/t10-ipc.scn.  Output: out/t10/{01-idle,02-idle60,03-end}.png, run.log; out/t10/ipc/{01-idle,02-menu,
# 03-idle2}.png (compared with scn/ref); out/idle.png = copy of out/t10/01-idle.png; out/t10/top50.txt.
ROOT=$(cd "$(dirname "$0")/.." && pwd)
PORT=${PORT:-17191}
rm -rf "$ROOT/out/t10/ipc"
python3 "$ROOT/tools/ipc-client.py" "$PORT" "$ROOT/scn/t10-ipc.scn" "$ROOT/out/t10/ipc" > "$ROOT/out/t10-ipc-client.log" 2>&1 &
CL=$!
IPC=$PORT "$ROOT/tools/run-pc.sh" t10 -- --top 50 "$@"
RC=$?
wait $CL; CRC=$?
echo "t10: runner exit $RC, ipc client exit $CRC" >&2
[ -f "$ROOT/out/t10/01-idle.png" ] && cp "$ROOT/out/t10/01-idle.png" "$ROOT/out/idle.png"
grep -E ' stats +top' "$ROOT/out/t10/run.log" > "$ROOT/out/t10/top50.txt"
echo "== SExit / fatal lines:" >&2
grep -E 'STOP:|svc 3 \(firmware' "$ROOT/out/t10/run.log" >&2
echo "== IPC shots vs reference:" >&2
python3 "$ROOT/tools/scn-compare.py" "$ROOT/out/t10/ipc" "$ROOT/scn/ref"
exit $RC
