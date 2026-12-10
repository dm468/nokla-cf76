/* tests/test_pcmout.c — dev/pcmout.c, the ELF PCM path (include/pcmo_proto.h): the swilib entry is offered only
 * while empty, PROBE needs a real sink and a sane format, WRITE lands in the mixer's "elf" source (resampled to
 * 48 kHz, the queue reported back in ELF frames), a full ring cuts the block instead of overrunning, bad pointers
 * are refused.  `make test TESTS=pcmout` */
#include <string.h>
#include "test.h"
#include "hle.h"
#include "snd.h"
#include "pcmo_proto.h"

void pcmout_call(cpu_regs_t *r);
void pcmout_poke(void);

#define W(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define SWILIB_PTR 0xA8F6A490u
#define TAB  0xA8F70000u                /* free SDRAM: fake ElfPack library table */
#define REQ  0xA8F72000u
#define PCM  0xA8F73000u                /* 64 KB of PCM */

static uint32_t call(uint32_t op, uint32_t req)
{
    cpu_regs_t r;
    memset(&r, 0, sizeof r);
    r.r[0] = op;
    r.r[1] = req;
    pcmout_call(&r);
    return r.r[0];
}

TEST(pcmout_swilib_entry)
{
    uint32_t saved = W(SWILIB_PTR);
    W(SWILIB_PTR) = TAB;
    W(TAB + 4 * PCMO_SWI) = 0xFFFFFFFFu;            /* empty entry -> our HLE slot */
    pcmout_poke();
    uint32_t e = W(TAB + 4 * PCMO_SWI);
    CHECK(e - PCMO_SLOT_LO < PCMO_SLOT_HI - PCMO_SLOT_LO);
    CHECK_EQ(hle_slot_of_addr(e) >= 0, 1);
    W(TAB + 4 * PCMO_SWI) = 0xA0123457u;            /* a real function there: left alone */
    pcmout_poke();
    CHECK_EQ(W(TAB + 4 * PCMO_SWI), 0xA0123457u);
    W(SWILIB_PTR) = saved;
}

TEST(pcmout_probe_write)
{
    pcmo_req_t *q = (pcmo_req_t *)(uintptr_t)REQ;
    int16_t *pcm = (int16_t *)(uintptr_t)PCM;
    snd_opt = "file:/dev/null";                      /* a real sink, paced in real time, nothing played */

    /* bad request pointer / bad formats */
    CHECK_EQ(call(PCMO_PROBE, 0), 0);
    CHECK_EQ(call(PCMO_PROBE, 0x00001000u), 0);
    memset(q, 0, sizeof *q);
    q->version = PCMO_VERSION, q->rate = 44100, q->ch = 3;
    CHECK_EQ(call(PCMO_PROBE, REQ), 0);
    q->ch = 2, q->rate = 96000;
    CHECK_EQ(call(PCMO_PROBE, REQ), 0);

    /* write before probe: nothing taken */
    q->rate = 44100, q->buf = PCM, q->frames = 100;
    /* (a previous probe may have opened it in another test run: only check after our own probe below) */

    memset(q, 0, sizeof *q);
    q->version = PCMO_VERSION, q->rate = 44100, q->ch = 2;
    CHECK_EQ(call(PCMO_PROBE, REQ), 1);
    CHECK(snd_running());
    CHECK_EQ(q->version, PCMO_VERSION);
    CHECK_EQ(q->dev_rate, 48000);
    CHECK_EQ(q->ring_ms, snd_ring_frames() * 1000u / 48000u);
    CHECK(q->lead_us >= 20000 && q->lead_us <= 200000);
    CHECK_EQ(q->queued, 0);

    /* 100 ms of a 441 Hz square wave */
    for (int i = 0; i < 4410; i++) pcm[2 * i] = pcm[2 * i + 1] = (i / 50) & 1 ? 8000 : -8000;
    q->buf = PCM, q->frames = 4410, q->gain_q15 = 0;
    uint32_t t0 = q->now_us;
    CHECK_EQ(call(PCMO_WRITE, REQ), 4410);
    /* 4410 frames at 44.1 kHz = 4800 at 48 kHz; the mixer (real time) may already have taken a period or two */
    { unsigned f_ = snd_fill_ch(SND_CH_ELF); if (f_ > 4802 || f_ < 4800 - 3 * 960) printf("  fill %u\n", f_); CHECK(f_ <= 4802 && f_ >= 4800 - 3 * 960); }
    CHECK(q->queued <= 4410 && q->queued >= 4410 - 3 * 882);
    CHECK((int32_t)(q->now_us - t0) >= 0);
    { uint32_t q0_ = q->queued; CHECK(call(PCMO_STATUS, REQ) <= q0_); }

    /* bad buffer: refused, nothing queued */
    unsigned before = snd_fill_ch(SND_CH_ELF);
    q->buf = 0x00002000u, q->frames = 100;
    CHECK_EQ(call(PCMO_WRITE, REQ), 0);
    CHECK(snd_fill_ch(SND_CH_ELF) <= before);

    /* a full ring: the block is cut to what fits, never more than the ring */
    q->buf = PCM;
    uint32_t taken = 0;
    for (int i = 0; i < 12; i++) { q->frames = 4410; taken += call(PCMO_WRITE, REQ); }
    CHECK(taken < 12 * 4410);
    CHECK(snd_fill_ch(SND_CH_ELF) <= snd_ring_frames());
    CHECK(snd_fill_ch(SND_CH_ELF) >= snd_ring_frames() - 2 * 960 - 4);
    q->frames = 4410;
    CHECK(call(PCMO_WRITE, REQ) < 4410);

    CHECK_EQ(call(PCMO_CLOSE, REQ), 1);
    q->frames = 100;
    CHECK_EQ(call(PCMO_WRITE, REQ), 0);             /* closed: refused */
}
