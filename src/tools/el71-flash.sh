#!/bin/sh
# el71-flash.sh — PC side of the EL71 flash mode ("Режим прошивки", runner --bootmode, README-phone.md).
# On the Nokia: KaiOS app EL71 -> "Режим прошивки" (or: el71-flash.sh start).  The runner then waits on the phone's
# tcp 127.0.0.1:2771 like a real EL71 on a data cable: switched OFF until its power key (the GREEN key of the Nokia,
# EL71_BOOT_KEY) is pressed, then the boot ROM answers "AT" and the flash tool uploads its loader; reads/writes go to
# the EL71 flash (user.work).  After 'Q' (loader quit) or a PC disconnect the EL71 is off again: press green again.
#
#   el71-flash.sh start [HOURS]         start the flash mode on the phone (el71.sh flash; KaiOS stops)
#   el71-flash.sh stop                  leave the flash mode (= "back" / red held 1 s on the Nokia); KaiOS comes back
#   el71-flash.sh connect               adb forward tcp:$PORT -> phone tcp:2771 and check that the flash mode waits
#   el71-flash.sh poweron | poweroff    = the power key on the Nokia (switch EL71 on into the boot ROM / restart it) |
#                                         switch it off (SIGUSR2 / SIGUSR1 to the runner)
#   el71-flash.sh log [N]               last N (default 60) lines of the flash-mode log incl. the byte trace ("wire")
#   el71-flash.sh siepatcher ARGS...    connect + run siepatcher (chaosloader -emulator ARGS) through /tmp/siemens.sock
#                                       and press the power key for it (SIEPATCHER_PRESS=0: press green yourself):
#        el71-flash.sh siepatcher -read_flash -flash_file ff.bin                   (whole 64 MB, ~10-15 min)
#        el71-flash.sh siepatcher -read_flash -base_addr 0xA0000000 -length 0x40000 -flash_file b.bin
#        el71-flash.sh siepatcher -apply_patch -patch_file x.vkp [-dry_run]
#        el71-flash.sh siepatcher -revert_patch -patch_file x.vkp [-dry_run]
#        el71-flash.sh siepatcher -write_flash -base_addr 0xA1000000 -length 0x40000 -flash_file b.bin
#   el71-flash.sh vbox [relay | reconnect VM | pipe | pty]
#                                       connect + VirtualBox (Windows XP + V_Klay) instructions.  "relay": keeps the
#                                       VM's COM port (tcpclient 127.0.0.1:2772) connected while the flash mode / adb
#                                       come and go (tools/el71-com-relay.py); "reconnect VM": re-attaches COM1 of a
#                                       running VM to 127.0.0.1:$PORT (VBoxManage controlvm changeuartmode1);
#                                       "pipe": host pipe /tmp/el71-com1 (socat ...,fork); "pty": /tmp/el71-tty
# Env: PORT (PC tcp port, default 2771)  ADB_SERIAL (default: first adb device), ADB_WIFI
#      SIEPATCHER (default bin/chaosloader = siepatcher + tools/siepatcher/emulator-boot.patch; built if missing)
#      NOADB=1: no adb (runner on the PC: el71run --bootmode=$PORT ...; poweron/poweroff then need EL71_PID=its pid)
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
PORT=${PORT:-2771}
P=/data/local/el71n
SOCK=/tmp/siemens.sock
pick() {
    for S in ${ADB_SERIAL:-$(adb devices 2>/dev/null | awk 'NR>1 && $2=="device" {print $1; exit}')} ${ADB_WIFI:-}; do
        case $S in *:*) adb connect $S >/dev/null 2>&1 ;; esac
        [ "$(adb -s $S get-state 2>/dev/null)" = device ] && { A="adb -s $S"; return 0; }
    done
    return 1
}
connect() {
    [ "${NOADB:-0}" = 1 ] && return 0
    pick || { echo "el71-flash: phone not reachable over adb" >&2; exit 1; }
    $A forward tcp:$PORT tcp:2771 >/dev/null || { echo "el71-flash: adb forward failed" >&2; exit 1; }
    if ! $A shell "pgrep -x el71run >/dev/null && grep -q 'FLASH MODE' $P/out/el71/run.log 2>/dev/null"; then
        echo "el71-flash: the phone is not in the flash mode: KaiOS app EL71 -> \"Режим прошивки\" (or $0 start)" >&2
        exit 1
    fi
    echo "el71-flash: tcp 127.0.0.1:$PORT -> EL71 flash mode on the phone"
}
signal_runner() {   # $1 = USR2 (power key) | USR1 (power off)
    if [ "${NOADB:-0}" = 1 ]; then
        [ -n "${EL71_PID:-}" ] || { echo "el71-flash: NOADB=1: set EL71_PID=<pid of the el71run / qemu-arm>" >&2; return 1; }
        kill -$1 "$EL71_PID"
        return
    fi
    pick || { echo "el71-flash: phone not reachable over adb" >&2; return 1; }
    $A shell "RP=\$(cat $P/out/el71/runner.pid 2>/dev/null); [ -n \"\$RP\" ] && grep -q 'FLASH MODE' $P/out/el71/run.log && kill -$1 \$RP && echo ok" |
        grep -q ok || { echo "el71-flash: the flash mode is not running on the phone" >&2; return 1; }
}
case "${1:-}" in
start)
    pick || { echo "el71-flash: phone not reachable over adb" >&2; exit 1; }
    $A shell "sh $P/el71.sh flash ${2:-}"
    ;;
stop)
    exec "$ROOT/tools/el71-phone.sh" stop
    ;;
connect)
    connect
    ;;
poweron)
    signal_runner USR2 && echo "el71-flash: power key pressed (EL71 starts into the boot ROM)"
    ;;
poweroff)
    signal_runner USR1 && echo "el71-flash: EL71 switched off (power key / poweron for the next session)"
    ;;
log)
    pick || { echo "el71-flash: phone not reachable over adb" >&2; exit 1; }
    $A shell "tail -n ${2:-60} $P/out/el71/run.log"
    ;;
siepatcher)
    shift
    SP=${SIEPATCHER:-$ROOT/bin/chaosloader}
    if [ ! -x "$SP" ]; then
        sh "$ROOT/tools/siepatcher/build.sh" || exit 1     # fetches upstream siepatcher + emulator-boot.patch
    fi
    command -v socat >/dev/null || { echo "el71-flash: socat missing (sudo apt install socat)" >&2; exit 1; }
    connect
    "$SP" -emulator "$@" &
    SPID=$!
    for i in $(seq 1 50); do [ -S $SOCK ] && break; sleep 0.1; done
    socat UNIX-CONNECT:$SOCK TCP:127.0.0.1:$PORT &
    XPID=$!
    if [ "${SIEPATCHER_PRESS:-1}" = 1 ]; then
        sleep 1
        signal_runner USR2 || echo "el71-flash: press the green key on the Nokia (the EL71 power key)"
    fi
    wait $SPID
    RC=$?
    kill $XPID 2>/dev/null
    exit $RC
    ;;
vbox)
    case "${2:-}" in
    relay)
        RPORT=${RELAY_PORT:-2772}
        echo "el71-flash: VM COM1 = tcpclient 127.0.0.1:$RPORT -> relay -> 127.0.0.1:$PORT (Ctrl-C to stop)"
        [ "${NOADB:-0}" = 1 ] || { pick && $A forward tcp:$PORT tcp:2771 >/dev/null; } ||
            echo "el71-flash: phone not reachable now; the relay connects when it is"
        exec python3 "$ROOT/tools/el71-com-relay.py" $RPORT $PORT ;;
    reconnect)
        [ -n "${3:-}" ] || { echo "usage: $0 vbox reconnect \"<VM name>\"" >&2; exit 1; }
        connect
        VBoxManage controlvm "$3" changeuartmode1 disconnected 2>/dev/null
        VBoxManage controlvm "$3" changeuartmode1 tcpclient 127.0.0.1:$PORT && echo "el71-flash: COM1 of \"$3\" re-attached"
        exit ;;
    pipe)
        connect
        echo "el71-flash: host pipe /tmp/el71-com1 -> tcp 127.0.0.1:$PORT (Ctrl-C to stop)"
        rm -f /tmp/el71-com1
        exec socat UNIX-LISTEN:/tmp/el71-com1,fork TCP:127.0.0.1:$PORT ;;
    pty)
        connect
        echo "el71-flash: serial port /tmp/el71-tty -> tcp 127.0.0.1:$PORT (Ctrl-C to stop)"
        exec socat PTY,link=/tmp/el71-tty,raw,echo=0 TCP:127.0.0.1:$PORT,forever ;;
    esac
    connect
    cat <<EOF
VirtualBox (VM switched off), COM1 of the Windows XP VM straight to the adb forward port:
  VBoxManage modifyvm "<VM>" --uart1 0x3F8 4 --uartmode1 tcpclient 127.0.0.1:$PORT
(or GUI: Settings -> Serial Ports -> Port 1: enable, COM1, Port Mode "TCP", tick "Connect to existing
 pipe/socket", Path/Address 127.0.0.1:$PORT).  The VM opens the connection once, when it starts: start the flash
 mode and "$0 connect" FIRST, then the VM.  If the flash mode was restarted while the VM runs:
  $0 vbox reconnect "<VM>"     (re-attaches COM1 of the running VM)
 or use the relay that survives flash-mode restarts (VM COM1 = tcpclient 127.0.0.1:2772 instead):
  $0 vbox relay                (keep it running in a terminal)
In V_Klay: the NewSGOLD/EL71 driver (.vkd), port COM1, any speed (there is no real baud rate).  Press "Connect"
(or read); when V_Klay says "Shortly press Power button", press the GREEN key on the Nokia (= the EL71 power key):
the boot ROM answers and V_Klay uploads its loader.  After V_Klay disconnects (Q) the EL71 is off again: press green
for the next session.  Byte trace of the session: $0 log 200.
EOF
    ;;
*)
    sed -n '2,29p' "$0"; exit 1 ;;
esac
