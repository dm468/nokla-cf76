/* dev/baseband.c — DSP / GPRSCU / AFC / TPU stage-1 stubs (M1-T6b; see include/baseband.h, E §2/§3/§8).
 *
 * DSP protocol as the ARM side uses it (E §1, decompiled A09852CA / A0985288 / A09851A8 / A0A76344 / A0A746E2):
 *   - A0A74508: wait until F6000024 bit0 == 0 (SExit 6 after 0x1E ticks)  -> COM_STATUS always 0
 *   - A0985288: ID = *(u16 *)F6001000, A098523C looks it up in A0C6B574 (SExit 0xE if absent) -> 0x0801
 *   - A09851A8: per record {type @F6001004, addr @+6, len @+8, words @+A..}; F600001C = 1, SCU+30 pulse,
 *     spin on F6000024 bit0 (no timeout) until type 2 (BRANCH)                            -> swallowed
 *   - A0985180: ARM clears shared RAM itself (0x600 halfwords), then runtime commands on pipe 0:
 *     cmd @F600100A, F600001C = 1 << pipe, wait bit, then *cmd != 0 required (0 = DSP rejected) -> cmd := -cmd
 * Pipe 1/2 (audio) command words at F6001042 / F600107A, same handshake.
 * No DSP->ARM interrupt (SCU DSP_SRC0-3) is ever raised: voice/PCM/MIDI players just wait (E §2).
 * Port notes: register layout and ID from pmb887x-emu dsp.c / cpu_modules.c (GPL-2.0). */
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include "dev.h"
#include "mem.h"
#include "decode.h"
#include "log.h"
#include "pmb_mod.h"
#include "baseband.h"
#include "vdsp.h"

/* ================================================================ DSP */
#define DSP_SHM_BYTES (DSP_IO_SIZE - DSP_RAM_BASE)      /* 0x1800, ARM window documented as 0xC00 (E §1.1) */
#define DSP_BOOT_TYPE 2                                  /* halfword index of the record type (F6001004) */
static const unsigned pipe_word[3] = { 0x0A / 2, 0x42 / 2, 0x7A / 2 };   /* F600100A, F6001042, F600107A */

static struct {
    pmod_clc_t clc;
    bool clc_written;
    uint32_t regs[DSP_RAM_BASE / 4];   /* other registers below the RAM: plain storage */
    dsp_stats_t st;
} dsp;
/* Shared RAM lives at the plain-memory alias MMIO_ALIAS_DSP + 0x1000 (M2-T2): code whose literal pointers
 * tools/mkimage.py redirected (patches/mmio-alias.tsv) reads/writes it without traps; trapped accesses to
 * F6001000.. land in the same memory. */
static uint16_t *dsp_shm;
static bool dsp_lle_active;
#define SHM (dsp_shm)

const dsp_stats_t *dsp_get_stats(void) { return &dsp.st; }

void dsp_rearm_boot(void)
{
    dsp.st.booted = false;
    SHM[0] = DSP_ROM_MASK_ID;      /* the ROM publishes its mask ID after reset (E §2) */
}

/* is runtime command c accepted by ROM mask 0801?  1..67 (RF_ADAPT = 67 is the highest used at init);
 * 41 (MP3) is rejected on the EL71 (E §1.3) */
static bool dsp_cmd_ok(int16_t c) { return c >= 1 && c <= 67 && c != 41; }

static void dsp_boot_record(void)
{
    uint16_t type = SHM[DSP_BOOT_TYPE];
    dsp.st.boot_records++;
    if (type < 6) dsp.st.boot_types[type]++;
    if (type <= 1) dsp.st.boot_words += SHM[DSP_BOOT_TYPE + 2];
    LOGT("dsp", "boot record %u: type %u addr %04x len %u", dsp.st.boot_records, type, SHM[DSP_BOOT_TYPE + 1],
         SHM[DSP_BOOT_TYPE + 2]);
    if (type == DSP_BOOT_TYPE /* BRANCH */) {
        dsp.st.booted = true;
        dsp.st.boots++;
        LOGI("dsp", "DSP boot stream done: %u records (PLOAD %u, DLOAD %u), %u words; stub DSP running",
             dsp.st.boot_records, dsp.st.boot_types[0], dsp.st.boot_types[1], dsp.st.boot_words);
    }
}

/* EL71_DSP_CMDLOG=N: log the first N COM_SET writes after boot (value, pipe 0 word, caller) */
static int cmdlog_left = -1;
static void dsp_com_set(uint32_t v)
{
    if (cmdlog_left < 0) { const char *e = getenv("EL71_DSP_CMDLOG"); cmdlog_left = e ? atoi(e) : 0; }
    if (dsp.st.booted && cmdlog_left > 0) {
        cmdlog_left--;
        LOGI("dsp", "COM_SET %04x pipe0 %d %04x %04x %04x %04x pc=%08x lr=%08x", v, (int16_t)SHM[5], SHM[2], SHM[3], SHM[4],
             SHM[6], bus_cur_pc, bus_cur_lr);
    }
    if (!dsp.st.booted) {
        if (v & 1) dsp_boot_record();
        return;
    }
    if (v & ~7u) dsp_audio_com_set(v & 0xFFF8u);   /* buffer flags: PCM playback (dev/dsp_audio.c) */
    for (int p = 0; p < 3; p++) {
        if (!(v & (1u << p))) continue;
        uint16_t *w = &SHM[pipe_word[p]];
        int16_t c = (int16_t)*w;
        dsp.st.last_cmd[p] = (uint16_t)c;
        if (dsp_cmd_ok(c)) {
            if (p == 0) vdsp_cmd(c, w);                 /* --cell: the virtual cell (src/gsm/vdsp.c) */
            dsp_audio_cmd(p, c, w + 1);
            *w = (uint16_t)-c;
            dsp.st.cmds[p]++;
        } else {
            *w = 0;
            dsp.st.rejected++;
            if (log_once(0xD5900000000ull | ((uint64_t)p << 16) | (uint16_t)c))
                LOGI("dsp", "pipe %d: command %d rejected (stub) pc=%08x", p, c, bus_cur_pc);
        }
        LOGT("dsp", "pipe %d cmd %d -> %d", p, c, (int16_t)*w);
    }
}

static uint32_t shm_read(uint32_t off, unsigned size)
{
    const uint8_t *b = (const uint8_t *)SHM;
    uint32_t v = 0;
    for (unsigned i = 0; i < size && off + i < DSP_SHM_BYTES; i++) v |= (uint32_t)b[off + i] << (8 * i);
    return v;
}
static void shm_write(uint32_t off, uint32_t v, unsigned size)
{
    uint8_t *b = (uint8_t *)SHM;
    for (unsigned i = 0; i < size && off + i < DSP_SHM_BYTES; i++) b[off + i] = (uint8_t)(v >> (8 * i));
}

static uint32_t dsp_read(void *o, uint32_t off, unsigned size)
{
    if (off >= DSP_RAM_BASE) return shm_read(off - DSP_RAM_BASE, size);
    if (dsp_lle_active) return dsp_lle_read(o, off, size);      /* --dsp=lle: dev/dsp_lle.c */
    uint32_t a = off & ~3u, v;
    switch (a) {
    case DSP_CLC: v = pmod_clc_get(&dsp.clc); break;
    case DSP_ID: v = 0xF022C031; break;
    case DSP_SEM_SET: case DSP_SEM_CLEAR: case DSP_COM_SET: case DSP_COM_CLEAR: v = 0; break;  /* write-only */
    case DSP_SEM_STATUS: v = 0; break;       /* every semaphore owned by the MCU */
    case DSP_COM_STATUS: v = dsp_audio_status() | vdsp_status(); break;   /* never busy; PCM buffer flags + --cell bits */
    default:
        v = dsp.regs[a / 4];
        if (log_once(0xD5800000000ull | a)) LOGI("dsp", "read of unmodelled DSP reg +%03x pc=%08x", a, bus_cur_pc);
        break;
    }
    return pmod_rd_sub(v, off, size);
}

static void dsp_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    if (off >= DSP_RAM_BASE) { shm_write(off - DSP_RAM_BASE, val, size); return; }
    if (dsp_lle_active) { dsp_lle_write(o, off, val, size); return; }
    uint32_t a = off & ~3u;
    uint32_t v = pmod_wr_sub(0, off, val, size);
    switch (a) {
    case DSP_CLC: {
        bool was_off = !pmod_clc_enabled(&dsp.clc);
        pmod_clc_set(&dsp.clc, pmod_wr_sub(pmod_clc_get(&dsp.clc), off, val, size));
        /* A09852CA writes 0x100 at the start of the DSP bring-up: the (re)started ROM publishes its mask ID */
        if ((!dsp.clc_written || was_off) && pmod_clc_enabled(&dsp.clc)) {
            if (dsp.clc_written) LOGI("dsp", "DSP clock re-enabled: expecting a new boot stream");
            dsp_rearm_boot();
        }
        dsp.clc_written = true;
        break;
    }
    case DSP_COM_SET: dsp_com_set(v); break;
    case DSP_COM_CLEAR: dsp_audio_com_clear(v); break;   /* ARM took a DSP->ARM buffer (AMR recorder flag 14) */
    case DSP_SEM_SET: case DSP_SEM_CLEAR: case DSP_SEM_STATUS: case DSP_COM_STATUS: break;
    case DSP_ID: break;
    default:
        dsp.regs[a / 4] = pmod_wr_sub(dsp.regs[a / 4], off, val, size);
        if (log_once(0xD5810000000ull | a))
            LOGI("dsp", "write of unmodelled DSP reg +%03x <- %x pc=%08x", a, val, bus_cur_pc);
        break;
    }
}
static const mmio_ops_t dsp_ops = { dsp_read, dsp_write };

/* ================================================================ GPRSCU, AFC (register files) */
typedef struct bbdev {
    const char *name;
    uint32_t base, size, id;
    pmod_clc_t clc;
    uint32_t *w;
} bbdev_t;

static uint32_t gprscu_rd(bbdev_t *d, uint32_t a)
{
    switch (a) {
    case GPRSCU_STAT: return 32u << GPRSCU_STAT_INPUT_FREE_SHIFT;   /* input FIFO empty, nothing to read */
    case GPRSCU_DATA: return 0;
    case GPRSCU_CON: return d->w[a / 4] & ~(GPRSCU_CON_INIT | GPRSCU_CON_BUSY);   /* commands done at once */
    }
    return d->w[a / 4];
}

static uint32_t bb_read(void *o, uint32_t off, unsigned size)
{
    bbdev_t *d = o;
    uint32_t a = off & ~3u, v;
    if (a == 0x00) v = pmod_clc_get(&d->clc);
    else if (a == 0x08) v = d->id;
    else if (d->base == PMB8876_GPRSCU_BASE) v = gprscu_rd(d, a);
    else v = d->w[a / 4];
    return pmod_rd_sub(v, off, size);
}
static void bb_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    bbdev_t *d = o;
    uint32_t a = off & ~3u;
    if (a == 0x00) { pmod_clc_set(&d->clc, pmod_wr_sub(pmod_clc_get(&d->clc), off, val, size)); return; }
    if (a == 0x08) return;
    d->w[a / 4] = pmod_wr_sub(d->w[a / 4], off, val, size);
    if (log_once(0xBB000000000ull | ((uint64_t)d->base >> 8 << 12) | a))
        LOGD("bb", "%s +%03x <- %08x pc=%08x (ignored)", d->name, a, val, bus_cur_pc);
}
static const mmio_ops_t bb_ops = { bb_read, bb_write };

static bbdev_t gprscu = { .name = "gprscu", .base = PMB8876_GPRSCU_BASE, .size = GPRSCU_IO_SIZE, .id = 0xF003C022 };
static bbdev_t afc = { .name = "afc", .base = PMB8876_AFC_BASE, .size = AFC_IO_SIZE, .id = 0xF004C011 };

/* ================================================================ TPU fallback */
static uint32_t qbit;
uint32_t tpu_qbit(void)
{
    qbit = (qbit + 1) & 0x3FF;
    return qbit;
}

static struct {
    bool regs_mapped, ram_mapped;
    pmod_clc_t clc;
    uint32_t w[TPU_RAM_BASE / 4];
    uint32_t *ram;                     /* (TPU_IO_SIZE - TPU_RAM_BASE) bytes at MMIO_ALIAS_TPU + 0x1000 (M2-T2) */
    uint64_t ram_writes;
} tpu;

static uint32_t tpu_read(void *o, uint32_t off, unsigned size)
{
    uint32_t a = off & ~3u, v;
    switch (a) {
    case TPU_CLC: v = pmod_clc_get(&tpu.clc); break;
    case TPU_ID: v = 0xF021C012; break;
    case TPU_COUNTER: v = tpu_qbit(); break;
    default: v = tpu.w[a / 4]; break;
    }
    return pmod_rd_sub(v, off, size);
}
static void tpu_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    uint32_t a = off & ~3u;
    if (a == TPU_CLC) { pmod_clc_set(&tpu.clc, pmod_wr_sub(pmod_clc_get(&tpu.clc), off, val, size)); return; }
    if (a == TPU_ID || a == TPU_COUNTER) return;
    tpu.w[a / 4] = pmod_wr_sub(tpu.w[a / 4], off, val, size);
    if (log_once(0x7B0000000000ull | a)) LOGD("tpu", "fallback: +%03x <- %08x pc=%08x (no timer model)", a, val, bus_cur_pc);
}
static const mmio_ops_t tpu_ops = { tpu_read, tpu_write };

/* TPU RAM F6401000..F6401FFF: RF/GSM event programs; nothing executes them (no RF on the Nokia, E §3) */
static uint32_t tpuram_read(void *o, uint32_t off, unsigned size) { return pmod_rd_sub(tpu.ram[off / 4], off, size); }
static void tpuram_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    tpu.ram[off / 4] = pmod_wr_sub(tpu.ram[off / 4], off, val, size);
    tpu.ram_writes++;
}
static const mmio_ops_t tpuram_ops = { tpuram_read, tpuram_write };

/* ================================================================ registration */
static void bb_reset(void)
{
    memset(&dsp, 0, sizeof dsp);
    memset(dsp_shm, 0, DSP_SHM_BYTES);
    pmod_clc_init(&dsp.clc);
    dsp_rearm_boot();
    bbdev_t *bb[] = { &gprscu, &afc };
    for (unsigned i = 0; i < ARRAY_SIZE(bb); i++) {
        memset(bb[i]->w, 0, bb[i]->size);
        pmod_clc_init(&bb[i]->clc);
        pmod_clc_set(&bb[i]->clc, MOD_CLC_DISR);
    }
    pmod_clc_init(&tpu.clc);
    memset(tpu.w, 0, sizeof tpu.w);
    memset(tpu.ram, 0, TPU_IO_SIZE - TPU_RAM_BASE);
    qbit = 0;
}

/* plain-memory aliases (M2-T2): RAM pages mapped once; the register page of each alias stays unmapped and is
 * registered as an MMIO region, so code that reaches registers from a redirected pointer still hits the model */
static void bb_map_aliases(void)
{
    if (dsp_shm) return;
    dsp_shm = mem_map_anon(MMIO_ALIAS_DSP + DSP_RAM_BASE, 0x2000, PROT_READ | PROT_WRITE, "dsp-ram-alias");
    tpu.ram = mem_map_anon(MMIO_ALIAS_TPU + TPU_RAM_BASE, TPU_IO_SIZE - TPU_RAM_BASE, PROT_READ | PROT_WRITE,
                           "tpu-ram-alias");
}

static int bb_init(void)
{
    bb_map_aliases();
    if (mmio_map(PMB8876_DSP_BASE, DSP_IO_SIZE, &dsp_ops, NULL, "dsp")) return -1;
    if (mmio_map(MMIO_ALIAS_DSP, DSP_RAM_BASE, &dsp_ops, NULL, "dsp-alias")) return -1;
    bbdev_t *bb[] = { &gprscu, &afc };
    for (unsigned i = 0; i < ARRAY_SIZE(bb); i++) {
        bb[i]->w = calloc(bb[i]->size / 4, 4);
        if (mmio_map(bb[i]->base, bb[i]->size, &bb_ops, bb[i], bb[i]->name)) return -1;
    }
    /* TPU: only what nobody else (T5 timer model) registered */
    if (!mmio_find(PMB8876_TPU_BASE)) {
        if (mmio_map(PMB8876_TPU_BASE, TPU_RAM_BASE, &tpu_ops, NULL, "tpu-stub")) return -1;
        tpu.regs_mapped = true;
    }
    if (!mmio_find(PMB8876_TPU_BASE + TPU_RAM_BASE)) {
        if (mmio_map(PMB8876_TPU_BASE + TPU_RAM_BASE, TPU_IO_SIZE - TPU_RAM_BASE, &tpuram_ops, NULL, "tpu-ram"))
            return -1;
        tpu.ram_mapped = true;
    }
    bb_reset();
    if (dsp_lle_enabled()) {                    /* --dsp=lle: real DSP (dev/dsp_lle.c) on the same shared RAM */
        if (dsp_lle_start(dsp_shm) == 0) dsp_lle_active = true;
        else LOGW("bb", "--dsp=lle: the DSP emulation did not start: falling back to the DSP stub");
    }
    if (!dsp_lle_active) vdsp_start(dsp_shm);   /* --cell */
    LOGD("bb", "DSP stub (mask %04x), GPRSCU, AFC%s%s", DSP_ROM_MASK_ID, tpu.regs_mapped ? ", TPU fallback regs" : "",
         tpu.ram_mapped ? ", TPU RAM" : "");
    return 0;
}

static void bb_fini(void)
{
    vdsp_report();
    const dsp_stats_t *s = &dsp.st;
    if (s->boot_records || s->cmds[0] || s->cmds[1] || s->cmds[2] || s->rejected)
        LOGI("dsp", "boot records %u (words %u, streams %u), commands pipe0 %u pipe1 %u pipe2 %u, rejected %u",
             s->boot_records, s->boot_words, s->boots, s->cmds[0], s->cmds[1], s->cmds[2], s->rejected);
}

/* prio 150: after the core/T5 models, so that the TPU fallback steps aside for a real TPU model */
EL71_DEVICE(baseband, .init = bb_init, .reset = bb_reset, .fini = bb_fini, .prio = 150);
