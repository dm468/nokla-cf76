#!/system/bin/sh
# snd.sh on|off|micon|micoff|status — speaker route for EL71 sound (runner --snd alsa -> /dev/snd/pcmC0D0p = MultiMedia1).
# Same controls as the audio HAL's "deep-buffer-playback" + "speaker" paths (/vendor/etc/mixer_paths_mtp.xml);
# "off" puts back the defaults of that file (what the HAL expects when it is idle).  Run on the phone as root.
TM=/system/bin/tinymix
case "$1" in
on)
    $TM -D 0 'PRI_MI2S_RX Audio Mixer MultiMedia1' 1 >/dev/null 2>&1
    $TM -D 0 'MI2S_RX Channels' One >/dev/null 2>&1
    $TM -D 0 'RX3 MIX1 INP1' RX1 >/dev/null 2>&1
    $TM -D 0 'RX3 Digital Volume' "${SND_VOL:-84}" >/dev/null 2>&1
    $TM -D 0 'SPK' Switch >/dev/null 2>&1
    ;;
off)
    $TM -D 0 'SPK' ZERO >/dev/null 2>&1
    $TM -D 0 'RX3 MIX1 INP1' ZERO >/dev/null 2>&1
    $TM -D 0 'RX3 Digital Volume' 84 >/dev/null 2>&1
    $TM -D 0 'PRI_MI2S_RX Audio Mixer MultiMedia1' 0 >/dev/null 2>&1
    ;;
micon)
    # EL71 microphone (runner --mic alsa, opened only while EL71 records): handset mic ADC1 -> DEC1 -> TERT_MI2S_TX ->
    # MultiMedia1 capture (/dev/snd/pcmC0D0c); = mixer_paths_mtp.xml "audio-record" + "handset-mic" (adc1)
    $TM -D 0 'DEC1 MUX' ADC1 >/dev/null 2>&1
    $TM -D 0 'ADC1_INP1 Switch' 1 >/dev/null 2>&1
    $TM -D 0 'ADC1 Volume' "${MIC_ADC_VOL:-6}" >/dev/null 2>&1
    $TM -D 0 'MultiMedia1 Mixer TERT_MI2S_TX' 1 >/dev/null 2>&1
    ;;
micoff)
    $TM -D 0 'MultiMedia1 Mixer TERT_MI2S_TX' 0 >/dev/null 2>&1
    $TM -D 0 'ADC1_INP1 Switch' 0 >/dev/null 2>&1
    $TM -D 0 'DEC1 MUX' ZERO >/dev/null 2>&1
    $TM -D 0 'ADC1 Volume' 4 >/dev/null 2>&1
    ;;
status)
    $TM -D 0 | grep -E "	(SPK|RX3 MIX1 INP1|RX3 Digital Volume|MI2S_RX Channels|PRI_MI2S_RX Audio Mixer MultiMedia1) "
    for f in /proc/asound/card0/pcm0p/sub0/status /proc/asound/card0/pcm0p/sub0/hw_params; do
        echo "== $f"; cat $f
    done
    ;;
*) echo "usage: snd.sh on|off|micon|micoff|status"; exit 1 ;;
esac
exit 0
