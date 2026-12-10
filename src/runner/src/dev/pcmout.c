/* dev/pcmout.c — "PCM out" for EL71 ELFs on the Nokia (protocol include/pcmo_proto.h; first user: OpenLara).
 *
 * An ELF that mixes its own sound (OpenLara: TR1 samples, 44.1 kHz stereo) hands the mixed blocks straight to the
 * runner's mixer (src/snd.c) as source "elf" (SND_CH_ELF), instead of through the EL71 firmware's PcmPlayer and
 * the emulated DSP.  The entry: swilib PCMO_SWI (0x3F8, empty in the EL71 sw45 library) of ElfPack's RAM library
 * table -> HLE slot PCMO_SLOT; the device puts it there only while the entry is empty, so a real EL71 (or this
 * runner with the entry taken) leaves it empty and the ELF falls back to the firmware path.
 *
 * Mixing, not exclusive: the stream is one more mixer source, summed with whatever the firmware plays (call
 * ring, SMS tone, key clicks; the firmware's audio path itself is untouched).  The sink is the runner's one sink
 * (--snd alsa | wav:PATH | file:PATH); without a real sink (no --snd = null) PROBE answers 0, so the ELF does
 * not spend CPU on sound nobody hears.
 *
 * Calls (HLE on thread F; r0 = op, r1 = pcmo_req_t * in ELF memory): PROBE / WRITE / STATUS / CLOSE (pcmo_proto.h).
 * Test knob EL71_PCM_WAV=PATH: the ELF's own stream as written (its rate, before resampling and mixing) is also
 * saved as a WAV file, to check gaps / levels of the ELF side alone. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "dev.h"
#include "hle.h"
#include "log.h"
#include "mem.h"
#include "timers.h"
#include "snd.h"
#include "pcmo_proto.h"

#define SWILIB_PTR 0xA8F6A490u          /* ElfPack: RAM library table (0 = flash A0074000) */
#define PCMO_SLOT  421                  /* free (gpu 420, exthp 410..414, hostnet 400..402, runner 496..511) */
#define W(a) (*(volatile uint32_t *)(uintptr_t)(a))

static struct {
    bool open;
    unsigned rate, ch;
    uint64_t frames, writes, calls, dry, clipped, write_ns;
    uint64_t q_sum, q_max, q_n;         /* queued (ELF frames) at each write: latency statistics */
    uint64_t last_write_ns;
    uint64_t drop0, dry0;               /* mixer counters at the probe */
    FILE *wav;
    uint64_t wav_frames;
} po;
static htimer_t *poke_timer;

static uint64_t now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ull + (uint64_t)t.tv_nsec;
}

/* 48 kHz ring frames -> ELF frames */
static uint32_t to_elf(uint64_t f48) { return po.rate ? (uint32_t)(f48 * po.rate / SND_RATE) : 0; }

static void wav_hdr(void)
{
    uint32_t data = (uint32_t)(po.wav_frames * po.ch * 2), v;
    uint16_t s;
    uint8_t h[44];
    memcpy(h, "RIFF", 4); v = 36 + data; memcpy(h + 4, &v, 4);
    memcpy(h + 8, "WAVEfmt ", 8); v = 16; memcpy(h + 16, &v, 4);
    s = 1; memcpy(h + 20, &s, 2); s = (uint16_t)po.ch; memcpy(h + 22, &s, 2);
    v = po.rate; memcpy(h + 24, &v, 4); v = po.rate * po.ch * 2; memcpy(h + 28, &v, 4);
    s = (uint16_t)(po.ch * 2); memcpy(h + 32, &s, 2); s = 16; memcpy(h + 34, &s, 2);
    memcpy(h + 36, "data", 4); memcpy(h + 40, &data, 4);
    long pos = ftell(po.wav);
    fseek(po.wav, 0, SEEK_SET);
    fwrite(h, 1, 44, po.wav);
    fseek(po.wav, pos < 44 ? 44 : pos, SEEK_SET);
    fflush(po.wav);
}

static void fill_out(pcmo_req_t *q)
{
    uint64_t dr, dry;
    snd_ch_counters(SND_CH_ELF, &dr, &dry);
    q->queued = to_elf(snd_fill_ch(SND_CH_ELF));
    q->lead_us = snd_lead_us();
    q->now_us = (uint32_t)(now_ns() / 1000);
    q->dev_rate = SND_RATE;
    q->ring_ms = snd_ring_frames() * 1000u / SND_RATE;
    q->dropped = to_elf(dr - po.drop0);
    q->dry = (uint32_t)po.dry;
}

static void log_stats(const char *why)
{
    if (!po.writes) return;
    LOGI("pcmout", "%s: %llu frames at %u Hz x %u in %llu writes (%.2f ms of ELF audio each), queued at write avg %.1f ms "
         "max %.1f ms (+ %.1f ms device lead), ran dry %llu, clipped %llu frames (ring full), runner cost %.1f us/write",
         why, (unsigned long long)po.frames, po.rate, po.ch, (unsigned long long)po.writes,
         po.frames * 1000.0 / po.rate / po.writes, po.q_n ? po.q_sum * 1000.0 / po.rate / po.q_n : 0.0,
         po.q_max * 1000.0 / po.rate, snd_lead_us() / 1000.0, (unsigned long long)po.dry,
         (unsigned long long)po.clipped, po.write_ns / 1000.0 / po.writes);
}

void pcmout_call(cpu_regs_t *r)
{
    uint32_t op = r->r[0], ra = r->r[1];
    r->r[0] = 0;
    po.calls++;
    if (!ra || !mem_writable(ra, sizeof(pcmo_req_t))) return;
    pcmo_req_t *q = (pcmo_req_t *)(uintptr_t)ra;
    switch (op) {
    case PCMO_PROBE: {
        snd_start();                    /* lazy: normally the DSP model starts the sink on the first sound */
        if (!snd_running()) { LOGI("pcmout", "ELF probe: no sound sink (no --snd): PCM path not offered"); return; }
        if (q->rate < 8000 || q->rate > 48000 || (q->ch != 1 && q->ch != 2)) {
            LOGW("pcmout", "ELF probe: unsupported %u Hz x %u", q->rate, q->ch);
            return;
        }
        if (po.open) log_stats("re-probe");
        uint64_t dr, dry;
        snd_ch_counters(SND_CH_ELF, &dr, &dry);
        unsigned rate = q->rate, ch = q->ch;
        FILE *wav = po.wav;
        memset(&po, 0, sizeof po);
        po.open = true, po.rate = rate, po.ch = ch, po.drop0 = dr, po.dry0 = dry;
        const char *wp = getenv("EL71_PCM_WAV");
        if (wav) fclose(wav);
        if (wp && *wp) {
            if ((po.wav = fopen(wp, "wb+"))) wav_hdr();
            else LOGW("pcmout", "cannot create %s", wp);
        }
        q->version = PCMO_VERSION;
        fill_out(q);
        LOGI("pcmout", "ELF opened the PCM path: %u Hz x %u -> mixer %u Hz (ring %u ms, lead %.1f ms)%s%s", rate, ch,
             SND_RATE, q->ring_ms, q->lead_us / 1000.0, po.wav ? ", copy to " : "", po.wav ? wp : "");
        r->r[0] = 1;
        return;
    }
    case PCMO_WRITE: {
        if (!po.open) { fill_out(q); return; }
        uint64_t t0 = now_ns();
        uint32_t n = q->frames, bytes = n * po.ch * 2;
        if (!n || n > 0x100000u || !mem_readable(q->buf, bytes)) { fill_out(q); return; }
        /* take what fits: a block cut at the end, never one with a hole in it */
        uint32_t fill = snd_fill_ch(SND_CH_ELF), ring = snd_ring_frames();
        uint32_t room = to_elf(ring > fill + 2 ? ring - fill - 2 : 0);
        uint32_t queued = to_elf(fill);
        if (!fill && po.writes && t0 - po.last_write_ns < 200000000ull) po.dry++;   /* still streaming, ring empty */
        if (n > room) po.clipped += n - room, n = room;
        unsigned g = q->gain_q15 && q->gain_q15 < 32768 ? q->gain_q15 : 32768;
        if (n) snd_push_ch(SND_CH_ELF, (const int16_t *)(uintptr_t)q->buf, n, po.ch, po.rate, g);
        if (po.wav && n) {
            fwrite((const void *)(uintptr_t)q->buf, po.ch * 2, n, po.wav);
            po.wav_frames += n;
            if (po.wav_frames / po.rate != (po.wav_frames - n) / po.rate) wav_hdr();   /* about once a second */
        }
        po.frames += n, po.writes++;
        po.q_sum += queued, po.q_n++;
        if (queued > po.q_max) po.q_max = queued;
        po.last_write_ns = now_ns();
        po.write_ns += po.last_write_ns - t0;
        if (po.writes % 1000 == 0) log_stats("running");
        fill_out(q);
        r->r[0] = n;
        return;
    }
    case PCMO_STATUS:
        fill_out(q);
        r->r[0] = q->queued;
        return;
    case PCMO_CLOSE:
        fill_out(q);
        if (po.open) log_stats("ELF closed the PCM path");
        if (po.wav) { wav_hdr(); fclose(po.wav); po.wav = NULL; }
        po.open = false;
        r->r[0] = 1;
        return;
    }
}

/* ElfPack builds its RAM library ~25 s after boot (and may rebuild it): keep our entry there while it is empty */
void pcmout_poke(void)
{
    uint32_t t = W(SWILIB_PTR), a = t + 4 * PCMO_SWI, v = hle_slot_addr(PCMO_SLOT);
    if (!t || !mem_writable(a, 4)) return;
    uint32_t cur = W(a);
    if (cur == v) return;
    if (cur < 0xFFFF0000u) {
        if (log_once(0x50434D0000000000ull | cur)) LOGW("pcmout", "swilib %03X is used (%08x): PCM path not offered", PCMO_SWI, cur);
        return;
    }
    W(a) = v;
    LOGI("pcmout", "swilib %03X -> HLE slot %u (PCM path offered to ELFs)", PCMO_SWI, PCMO_SLOT);
}
static void poke(void *o) { (void)o; pcmout_poke(); }

static int pcmout_init(void)
{
    const char *e = getenv("EL71_PCMOUT");      /* "0" / "off": never offer the path (ELFs use the firmware path) */
    if (e && (!strcmp(e, "0") || !strcmp(e, "off"))) return 0;
    hle_bind_fn(PCMO_SLOT, (void *)pcmout_call, 0, "pcmout");
    poke_timer = htimer_new("pcmout", poke, NULL);
    htimer_periodic_at(poke_timer, host_now_ns() + 1000000000ull, 2000000000ull);
    return 0;
}

static void pcmout_fini(void)
{
    if (po.open) log_stats("at exit");
    if (po.wav) { wav_hdr(); fclose(po.wav); po.wav = NULL; }
}

EL71_DEVICE(pcmout, .init = pcmout_init, .fini = pcmout_fini, .prio = 112);
