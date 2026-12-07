#!/bin/sh
# el71-obex.sh CMD ARGS... — files between the PC and EL71 (running on the Nokia) over EL71's data cable = OBEX.
# EL71 mode on the phone serves the cable (USART0) on tcp 127.0.0.1:2771 (EL71_CABLE in el71.sh); this script makes
# `adb forward tcp:2771 tcp:2771` and runs tools/el71-obex.py (AT -> AT^SQWE=3 -> OBEX Folder Browsing):
#   el71-obex.sh ls ['0:\Folder']            list
#   el71-obex.sh get '0:\Folder\file' [LOCAL]  from EL71
#   el71-obex.sh put LOCALFILE ['0:\Folder\']  to EL71
#   el71-obex.sh putdir LOCALDIR '0:\ZBin'     whole tree (same-size files skipped: can be resumed)
#   el71-obex.sh mkdir '0:\New' | rm '0:\file' | info | at 'AT+CGMR'
#   el71-obex.sh rmtree '0:\Dir' | verify LOCALDIR '4:\Dir' | df
#   several in one session: el71-obex.sh put a.jar '0:\' ';' ls '0:\'
#   serial port for other tools (obexftp, minicom...):  el71-obex.sh pty [/tmp/el71tty]  (socat, until Ctrl+C)
# Env: ADB_SERIAL (default: the first adb device), ADB_WIFI (IP:5555, also tried), EL71_OBEX_PORT (2771), NOADB=1 (no adb:
# connect to 127.0.0.1:PORT directly, e.g. a PC run of el71run with EL71_CABLE=PORT).
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
PORT=${EL71_OBEX_PORT:-2771}
[ $# -ge 1 ] || { sed -n '2,14p' "$0"; exit 1; }
if [ -z "${NOADB:-}" ]; then
    A=""
    for S in ${ADB_SERIAL:-$(adb devices 2>/dev/null | awk 'NR>1 && $2=="device" {print $1; exit}')} ${ADB_WIFI:-}; do
        case $S in *:*) adb connect $S >/dev/null 2>&1 ;; esac
        [ "$(adb -s $S get-state 2>/dev/null)" = device ] && { A="adb -s $S"; break; }
    done
    [ -n "$A" ] || { echo "el71-obex: phone not reachable over adb" >&2; exit 1; }
    $A shell "pgrep -x el71run >/dev/null" || { echo "el71-obex: EL71 is not running on the phone (start it first)" >&2; exit 1; }
    $A forward tcp:$PORT tcp:$PORT >/dev/null || exit 1
fi
if [ "$1" = pty ]; then
    L=${2:-/tmp/el71tty}
    echo "el71-obex: serial port $L -> EL71 cable (Ctrl+C to stop); e.g. obexftp -t $L -l '/'" >&2
    exec socat pty,link="$L",raw,echo=0 tcp:127.0.0.1:$PORT
fi
exec python3 "$ROOT/tools/el71-obex.py" -a 127.0.0.1:$PORT "$@"
