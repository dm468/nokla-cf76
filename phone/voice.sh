#!/system/bin/sh
# voice.sh on|off|status — Nokia 2780 cellular call audio without KaiOS (runner --modem ...,calls, src/gsm/voicepath.c).
# Speech stays in the Qualcomm voice path: modem vocoder <-> ADSP (CVD, VSID of VoiceMMode1) <-> codec; the apps CPU
# only routes it.  The audio HAL does the same for a call: use case USECASE_VOICEMMODE1_CALL (audio_platform_info.xml:
# PCM device 34 in and out, "hostless": opened and started, no data) + mixer_paths_mtp.xml paths "voicemmode1-call",
# "handset" (earpiece) and "handset-mic" (adc1).  Speaker phone: VOICE_OUT=speaker uses "speaker" instead of "handset".
# No ACDB calibration is sent (the HAL would): volume/echo cancelling may differ from KaiOS.  Live calls: 2026-12-09.
# Run on the phone as root; the runner calls it with on/off around the call.
TM=/system/bin/tinymix
set_() { $TM -D 0 "$1" "$2" >/dev/null 2>&1; }
get_() { $TM -D 0 "$1" 2>/dev/null | sed -n 's/.*>\([A-Za-z0-9_]*\).*/\1/p' | head -1; }
SAVE=${VOICE_SAVE:-/data/local/tmp/el71-voice.saved}
case "$1" in
on)
    # the runner's own speaker route (snd.sh: RX3 <- RX1, SPK) would also carry the call (RX1) to the loudspeaker
    # (user, 2026-12-09: "sounds like speakerphone"): remember it and switch it off for the call
    echo "SPK=$(get_ SPK) RX3=$(get_ 'RX3 MIX1 INP1')" > $SAVE
    set_ 'SPK' ZERO
    set_ 'RX3 MIX1 INP1' ZERO
    set_ 'PRI_MI2S_RX_Voice Mixer VoiceMMode1' 1
    set_ 'VoiceMMode1_Tx Mixer TERT_MI2S_TX_MMode1' 1
    if [ "${VOICE_OUT:-handset}" = speaker ]; then
        set_ 'MI2S_RX Channels' One
        set_ 'RX3 MIX1 INP1' RX1
        set_ 'RX3 Digital Volume' 84
        set_ 'SPK' Switch
    else
        set_ 'RX1 MIX1 INP1' RX1
        set_ 'RDAC2 MUX' RX1
        set_ 'RX1 Digital Volume' "${VOICE_VOL:-84}"
        set_ 'EAR PA Gain' POS_6_DB
        set_ 'EAR_S' Switch
    fi
    set_ 'ADC1 Volume' 6
    set_ 'DEC1 MUX' ADC1
    set_ 'ADC1_INP1 Switch' 1
    set_ 'IIR1 INP1 MUX' DEC1
    ;;
off)
    set_ 'IIR1 INP1 MUX' ZERO
    set_ 'ADC1_INP1 Switch' 0
    set_ 'DEC1 MUX' ZERO
    set_ 'ADC1 Volume' 4
    set_ 'EAR_S' ZERO
    set_ 'EAR PA Gain' POS_1P5_DB
    set_ 'RDAC2 MUX' ZERO
    set_ 'RX1 MIX1 INP1' ZERO
    set_ 'RX1 Digital Volume' 84
    if [ "${VOICE_OUT:-handset}" = speaker ]; then
        set_ 'SPK' ZERO
        set_ 'RX3 MIX1 INP1' ZERO
    fi
    set_ 'VoiceMMode1_Tx Mixer TERT_MI2S_TX_MMode1' 0
    set_ 'PRI_MI2S_RX_Voice Mixer VoiceMMode1' 0
    # give the runner its speaker route back if it had one before the call
    if [ -f $SAVE ]; then
        . $SAVE
        [ "$RX3" = RX1 ] && set_ 'RX3 MIX1 INP1' RX1
        [ "$SPK" = Switch ] && set_ 'SPK' Switch
        rm -f $SAVE
    fi
    ;;
status)
    $TM -D 0 2>/dev/null | grep -E "	(PRI_MI2S_RX_Voice Mixer VoiceMMode1|VoiceMMode1_Tx Mixer TERT_MI2S_TX_MMode1|RX1 MIX1 INP1|RDAC2 MUX|EAR_S|EAR PA Gain|DEC1 MUX|ADC1_INP1 Switch|IIR1 INP1 MUX|SPK) "
    for f in /proc/asound/card0/pcm34p/sub0/status /proc/asound/card0/pcm34c/sub0/status; do echo "== $f"; cat $f; done
    ;;
*) echo "usage: voice.sh on|off|status"; exit 1 ;;
esac
exit 0
