/* pcmo_proto.h — "PCM out": an EL71 ELF's own mixed PCM straight to the el71-native runner's sound mixer (runner
 * dev/pcmout.c), bypassing the EL71 firmware audio path (PcmPlayer -> DSP -> dev/dsp_audio.c).  Shared by the
 * runner and the ELFs (OpenLara port/phone/pcm_phone.c keeps a copy).
 *
 * ELF <-> runner: swilib entry PCMO_SWI (0x3F8, empty in the EL71 sw45 library, like TGP_SWI 0x3F7 next to it).
 * The runner points that entry of ElfPack's RAM library table at its HLE slot only while the entry is empty and
 * the runner has a sound sink (--snd alsa / wav / file).  Probe: the entry value lies in the HLE slot page
 * 0x0F000000..0x0F000FFF; anything else (a real EL71, an older runner, sound off) = path absent -> the ELF uses its
 * fallback (the firmware PCM path) or stays silent.
 * Call: uint32_t fn(uint32_t op, pcmo_req_t *req), synchronous (an HLE trap: no firmware code runs).
 *
 * The runner mixes the stream with the firmware's own sounds (rings, SMS, key clicks keep playing): it is one more
 * source of the runner's mixer (src/snd.c, 48 kHz stereo; the ELF's rate is resampled there).  Firmware audio
 * itself is never touched.
 *
 * Flow control is the ELF's: before mixing it asks how much is still queued (STATUS) and tops the queue up to its
 * own target (one game frame + margin).  WRITE never blocks; what does not fit in the ring (0.68 s) is dropped
 * and counted. */
#ifndef PCMO_PROTO_H
#define PCMO_PROTO_H
#include <stdint.h>

#define PCMO_SWI      0x3F8u
#define PCMO_SLOT_LO  0x0F000000u
#define PCMO_SLOT_HI  0x0F001000u
#define PCMO_VERSION  1

/* ops (r0); r1 = pcmo_req_t * */
enum {
    PCMO_PROBE  = 0,    /* in: version, rate, ch.  r0 = 1 ok (out: version, dev_rate, ring_ms) / 0 = not available */
    PCMO_WRITE  = 1,    /* in: buf, frames (S16 interleaved, rate/ch of the probe), gain_q15.  r0 = frames taken */
    PCMO_STATUS = 2,    /* r0 = queued (as below) */
    PCMO_CLOSE  = 3     /* the ELF stops: queued sound plays out, statistics logged.  r0 = 1 */
};

typedef struct {
    uint32_t version;   /* in: PCMO_VERSION; out (probe): the runner's */
    uint32_t rate;      /* in (probe): Hz of the ELF's PCM, 8000..48000 (OpenLara: 44100) */
    uint32_t ch;        /* in (probe): 1 or 2 */
    uint32_t buf;       /* in (write): PCM address (ELF memory) */
    uint32_t frames;    /* in (write): frames at buf */
    uint32_t gain_q15;  /* in (write): 0..32768 (0 counts as 32768: full scale) */
    /* out, every call: */
    uint32_t queued;    /* frames (at rate) waiting in the runner's ring, not yet mixed */
    uint32_t lead_us;   /* fixed latency after the ring: mixer lead + device buffer */
    uint32_t now_us;    /* runner's monotonic clock (us, wraps): lets the ELF time its own mixing */
    uint32_t dev_rate;  /* mixer / device rate (48000) */
    uint32_t ring_ms;   /* ring capacity */
    uint32_t dropped;   /* frames (at rate) dropped because the ring was full, since the probe */
    uint32_t dry;       /* times the stream ran dry while the ELF was still writing (audible gaps), since the probe */
    uint32_t pad[3];
} pcmo_req_t;

#endif
