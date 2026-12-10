/* dev/tpu.c — TPU F6400000 registers (counter frame, INT0 = Nucleus tick IRQ 119, INT1 IRQ 120, GP SRC 113..117).
 * M1-T5 (DESIGN §4.6, C §6).  Timing part of pmb887x-emu tpu.c (GPL-2.0): counter clock fSYS/RMC/L*K/6, frame =
 * OVERFLOW+1 ticks, INTn fires when the in-frame counter reaches INTn.  With fSYS 52 MHz, K/L = 1/4 and
 * OVERFLOW = 0x270F the frame is 10000 / 2.1667 MHz = 4.615 ms (216.7 ticks/s).
 * Not modelled: RF/GSM event RAM (F6401000.., dev/baseband.c stores it), OFFSET/SKIP/CORRECTION frame tweaks
 * (stored + logged once), counter reads: TPU_COUNTER returns tpu_qbit() (baseband.h, DESIGN §1: "small number").
 * No tick is lost: frames that pass while SRC0 is still pending are counted and re-raised one by one after the
 * firmware clears the request (tick hook ITCM 0x67C writes SRC0 |= CLRR), at least TPU_CATCHUP_NS apart: the tick
 * hook clears the request before it runs the L1 frame handler, and back-to-back ticks would starve the HISRs the
 * tick activates (L1 A0984EAE SExits "frame handler re-entered" if H_GSMFRM did not run in between).
 * Register alias (M2-T2): the L1 per-frame code reaches the TPU through literals that tools/mkimage.py redirected
 * (patches/mmio-alias.tsv) to MMIO_ALIAS_TPU, a plain RW page here (~15 register accesses per frame, no traps).
 * Guest writes there take effect at the next sync: any trapped TPU access, every INT0/INT1 frame callback and
 * every guest idle (vcpu idle hook) — i.e. before the frame they program, as on the hardware where these
 * registers act at frame boundaries.  After a sync the page mirrors the model (COUNTER = tpu_qbit()).
 * Thread F only. */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "dev.h"
#include "irq.h"
#include "log.h"
#include "timers.h"
#include "decode.h"
#include "pmb_mod.h"
#include "sysregs.h"
#include "baseband.h"
#include "mem.h"
#include "vcpu.h"
#include <sys/mman.h>

#define TPU_REGS_SIZE 0x1000u
#define TPU_ALIAS_REGS 0x100u                /* registers 0x00..0xFC are synced with the alias page */
#define TPU_BACKLOG_MAX 512   /* 2.4 s of frames: a host stall must not lose any (GSM L1 counts them) */
#define TPU_CATCHUP_NS  1000000ull   /* queued ticks: 1 ms apart (catch-up at ~4.6x the nominal rate) */

static struct {
    pmod_clc_t clc;
    uint32_t w[TPU_REGS_SIZE / 4];          /* plain storage for everything not modelled */
    uint32_t overflow, intr[2], param, gsmclk[3], K, L;
    pmod_src_t src[2], gp_src[5], rfssc_src;
    htimer_t *t_int[2], *t_catchup[2];
    uint32_t freq;
    uint64_t frame_ns_x1000;                /* frame length in ps (keeps 4.615384 ms exact enough) */
    bool enabled;
    unsigned backlog[2];
    uint64_t fired[2], dropped[2];
    /* ordered frame phases (2026-12-09 night): with both INT0 and INT1 running, frame k is delivered strictly as
     * INT0(k) -> [L1 frame code sets its next-frame slot] -> INT1(k) -> INT0(k+1): phase = the INT allowed next,
     * pending = it is raised and not acknowledged yet */
    int phase;
    bool pending[2];
    bool slot_seen;                         /* the L1 slot setter ran since the last INT0 ack */
    uint64_t int0_ack_ns;
    uint64_t waited_slot, timeout_slot, resync;
} tpu;

static volatile uint32_t *alias;           /* MMIO_ALIAS_TPU page (guest-visible copy of the registers) */
static uint32_t alias_mirror[TPU_ALIAS_REGS / 4];   /* what the model last put into the page */
static bool alias_syncing, alias_full_done;
static uint64_t alias_applied;
static uint32_t tpu_read(void *o, uint32_t off, unsigned size);
static void tpu_write(void *o, uint32_t off, uint32_t val, unsigned size);

/* apply guest writes made in the alias page, then refresh the page from the model */
static void tpu_alias_sync(void)
{
    if (!alias || alias_syncing) return;
    alias_syncing = true;
    bool applied = false;
    for (uint32_t a = 0; a < TPU_ALIAS_REGS; a += 4) {
        uint32_t v = alias[a / 4];
        if (v == alias_mirror[a / 4] || a == TPU_COUNTER || a == TPU_ID) continue;
        alias_applied++;
        applied = true;
        tpu_write(NULL, a, v, 4);
    }
    if (applied || !alias_full_done) {          /* full refresh only after changes */
        for (uint32_t a = 0; a < TPU_ALIAS_REGS; a += 4) alias[a / 4] = alias_mirror[a / 4] = tpu_read(NULL, a, 4);
        alias_full_done = true;
    } else {                                    /* registers that change on their own: counter, interrupt requests */
        static const uint8_t live[] = { TPU_COUNTER, TPU_RFSSC_SRC, TPU_GP_SRC0, TPU_GP_SRC1, TPU_GP_SRC2, TPU_GP_SRC3,
                                        TPU_GP_SRC4, TPU_SRC0, TPU_SRC1 };
        for (unsigned i = 0; i < ARRAY_SIZE(live); i++)
            alias[live[i] / 4] = alias_mirror[live[i] / 4] = tpu_read(NULL, live[i], 4);
    }
    alias_syncing = false;
}

static uint64_t ticks_to_ps(uint64_t ticks) { return tpu.freq ? ticks * 1000000000000ull / tpu.freq : 0; }

static uint64_t last_raise[2];
/* COUNTER while an INT1 is being served (GSM L1, 2026-12-09): the INT1 handler A0984E2E SExits unless the counter reads
 * between INT1 and INT1 + 900 ticks, and >= 2000 after its slot work (it runs the L1's next-frame actions there) */
static int last_int;
static uint32_t int1_reads;
/* The L1 reads COUNTER mostly from the alias page (no trap), so the value is fixed between syncs.  After an INT1
 * (until the next INT0) it is INT1 + 150: the INT1 handler A0984E2E wants INT1 <= c <= INT1 + 900 on entry and
 * c >= 2000 after its slot work, the frame code A0984836 (SExit 3) wants the position seen there >= INT1 + 100.
 * Otherwise the "small number" of tpu_qbit() (INT0 frame handler guard: <= 0x876). */
static uint32_t tpu_counter_now(void)
{
    /* an INT0 already requested means the frame handler (A0984836: counter + 100 <= next INT1, SExit 3) runs next */
    if (last_int == 1 && tpu.intr[1] + 150 < tpu.overflow) return tpu.intr[1] + 150;
    return tpu_qbit();
}

static uint32_t tpu_counter_now(void);
#define TPU_SLOT_WAIT_NS 3000000ull   /* INT1 waits at most this long after the INT0 ack for the frame code */
static bool tpu_ordered(void)
{
    return htimer_active(tpu.t_int[0]) && htimer_active(tpu.t_int[1]) && (tpu.src[0].value & MOD_SRC_SRE) &&
           (tpu.src[1].value & MOD_SRC_SRE);
}

static void raise_int(int i)
{
    if (tpu.src[i].value & MOD_SRC_SRR) return;
    if (!tpu.backlog[i]) return;
    for (int j = 0; j < 2; j++)                            /* request gone without our ack path: taken */
        if (tpu.pending[j] && !(tpu.src[j].value & MOD_SRC_SRR)) { tpu.pending[j] = false; tpu.phase = j ^ 1; }
    if (tpu_ordered()) {
        if (tpu.pending[0] || tpu.pending[1]) return;      /* the previous phase is not acknowledged yet */
        if (tpu.phase != i) {
            /* out of step (a dropped frame, a restart): resync when this INT has a whole frame more queued */
            if (tpu.backlog[i] < 2 || tpu.backlog[i ^ 1]) return;
            tpu.resync++;
            tpu.phase = i;
        }
        if (i == 1 && !tpu.slot_seen) {                    /* INT1(k) only after the frame code of k ran */
            uint64_t now = host_now_ns();
            if (now < tpu.int0_ack_ns + TPU_SLOT_WAIT_NS) {
                if (!htimer_active(tpu.t_catchup[1])) { tpu.waited_slot++; htimer_mod(tpu.t_catchup[1], tpu.int0_ack_ns + TPU_SLOT_WAIT_NS); }
                return;
            }
            tpu.timeout_slot++;
        }
    }
    /* (INT0/INT1 alternation and slot-state gating were tried for the TCH "slot set twice" SExit and removed: they
     * broke the idle L1 on the phone; the L1 slot setter itself is now tolerant, hle.tsv slot 286 l1_slot_set) */
    uint64_t now = host_now_ns();
    if (last_raise[i] && now - last_raise[i] < TPU_CATCHUP_NS) {   /* too close to the previous tick */
        if (!htimer_active(tpu.t_catchup[i])) htimer_mod(tpu.t_catchup[i], last_raise[i] + TPU_CATCHUP_NS);
        return;
    }
    last_raise[i] = now;
    tpu.backlog[i]--;
    tpu.pending[i] = true;
    if (getenv("EL71_TPU_TRACE")) LOGI("tpu", "raise INT%d (backlog %u)", i, tpu.backlog[i]);
    pmod_src_update(&tpu.src[i], 0, MOD_SRC_SETR);
}

static void catchup_cb(void *o) { tpu_alias_sync(); raise_int((int)(intptr_t)o); }

static void int_cb(void *o)
{
    int i = (int)(intptr_t)o;
    tpu_alias_sync();
    tpu.fired[i]++;
    if (tpu.backlog[i] < TPU_BACKLOG_MAX) tpu.backlog[i]++;
    else if (!tpu.dropped[i]++) LOGW("tpu", "INT%d backlog full (%d frames): firmware does not take tick IRQs", i, TPU_BACKLOG_MAX);
    raise_int(i);
}

/* recompute counter clock and (re)start the INT timers when timing parameters changed */
static void tpu_update(bool force)
{
    uint32_t rmc = pmod_clc_rmc(&tpu.clc);
    uint32_t ftpu = rmc ? cgu_fsys() / rmc : 0;
    if (tpu.gsmclk[2] & (TPU_GSMCLK3_INIT | TPU_GSMCLK3_LOAD)) {
        tpu.K = (tpu.gsmclk[0] & TPU_GSMCLK1_K) >> TPU_GSMCLK1_K_SHIFT;
        tpu.L = (tpu.gsmclk[1] & TPU_GSMCLK2_L) >> TPU_GSMCLK2_L_SHIFT;
        tpu.gsmclk[2] &= ~(TPU_GSMCLK3_INIT | TPU_GSMCLK3_LOAD);
    }
    uint32_t f;
    if (!tpu.L || !tpu.K) f = ftpu / 6;
    else f = (uint32_t)((uint64_t)ftpu / tpu.L * tpu.K / 6);
    bool en = pmod_clc_enabled(&tpu.clc) && f && (tpu.param & TPU_PARAM_TINI) && tpu.overflow >= 2;
    uint64_t frame_ps = 0;
    if (en) { tpu.freq = f; frame_ps = ticks_to_ps((uint64_t)tpu.overflow + 1); }
    static uint32_t armed_intr[2];
    if (!force && en == tpu.enabled && f == tpu.freq && frame_ps == tpu.frame_ns_x1000 && armed_intr[0] == tpu.intr[0] &&
        armed_intr[1] == tpu.intr[1]) return;
    armed_intr[0] = tpu.intr[0];
    armed_intr[1] = tpu.intr[1];
    bool was = tpu.enabled;
    tpu.enabled = en;
    tpu.freq = f;
    tpu.frame_ns_x1000 = frame_ps;
    tpu.phase = 0;                                   /* timeline restarts with INT0 */
    for (int i = 0; i < 2; i++) {
        if (!en) tpu.backlog[i] = 0;                 /* TINI=0 / CLC off restarts the counter: queued frames go */
        if (!en || tpu.intr[i] > tpu.overflow) { htimer_stop(tpu.t_int[i]); continue; }
        /* frame restarts now; INTi fires intr[i] ticks into every frame */
        uint64_t period = frame_ps / 1000, first = ticks_to_ps(tpu.intr[i]) / 1000;
        htimer_periodic_at(tpu.t_int[i], host_now_ns() + (first ? first : period), period);
    }
    if (en != was || en)
        LOGI("tpu", "%s: counter %u Hz (fSYS %u / RMC %u, K/L %u/%u), frame %u ticks = %.4f ms, INT0 %u INT1 %u (pc=%08x)",
             en ? "running" : "stopped", f, cgu_fsys(), rmc, tpu.K, tpu.L, tpu.overflow + 1, frame_ps / 1e9, tpu.intr[0],
             tpu.intr[1], bus_cur_pc);
}

static uint32_t tpu_read(void *o, uint32_t off, unsigned size)
{
    uint32_t a = off & ~3u, v;
    switch (a) {
    case TPU_CLC: v = pmod_clc_get(&tpu.clc); break;
    case TPU_ID: v = 0xF021C012; break;
    case TPU_OVERFLOW: v = tpu.overflow; break;
    case TPU_INT0: v = tpu.intr[0]; break;
    case TPU_INT1: v = tpu.intr[1]; break;
    case TPU_PARAM: v = tpu.param; break;
    case TPU_GSMCLK1: case TPU_GSMCLK2: case TPU_GSMCLK3: v = tpu.gsmclk[(a - TPU_GSMCLK1) / 4]; break;
    case TPU_COUNTER:
        v = tpu_counter_now();
        break;
    case TPU_SRC0: case TPU_SRC1: v = pmod_src_get(&tpu.src[(a - TPU_SRC0) / 4]); break;
    case TPU_GP_SRC0: case TPU_GP_SRC1: case TPU_GP_SRC2: case TPU_GP_SRC3: case TPU_GP_SRC4:
        v = pmod_src_get(&tpu.gp_src[(a - TPU_GP_SRC0) / 4]);
        break;
    case TPU_RFSSC_SRC: v = pmod_src_get(&tpu.rfssc_src); break;
    default: v = tpu.w[a / 4]; break;
    }
    return pmod_rd_sub(v, off, size);
}

static void tpu_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    uint32_t a = off & ~3u;
    uint32_t old = tpu_read(o, a, 4);
    uint32_t v = pmod_wr_sub(old, off, val, size);
    switch (a) {
    case TPU_CLC: pmod_clc_set(&tpu.clc, v); break;
    case TPU_ID: case TPU_COUNTER: return;
    case TPU_OVERFLOW: tpu.overflow = v & TPU_OVERFLOW_VALUE; break;
    case TPU_INT0: tpu.intr[0] = v; break;
    case TPU_INT1: tpu.intr[1] = v; break;
    case TPU_PARAM: tpu.param = v; break;
    case TPU_GSMCLK1: case TPU_GSMCLK2: case TPU_GSMCLK3: tpu.gsmclk[(a - TPU_GSMCLK1) / 4] = v; break;
    case TPU_SRC0: case TPU_SRC1: {
        int i = (a - TPU_SRC0) / 4;
        if ((v & MOD_SRC_CLRR) && last_int) {   /* INT0 ack: the frame handler runs next; INT1 ack: its handler is done */
            if (i == 1) LOGT("tpu", "INT1 ack pc=%08x", bus_cur_pc);
            last_int = 0;
            if (alias) alias[TPU_COUNTER / 4] = alias_mirror[TPU_COUNTER / 4] = tpu_counter_now();
        }
        bool was = tpu.src[i].value & MOD_SRC_SRR;
        pmod_src_set(&tpu.src[i], v);
        if ((v & MOD_SRC_CLRR) && was && tpu.pending[i]) {   /* this phase taken: the other INT is next */
            tpu.pending[i] = false;
            tpu.phase = i ^ 1;
            if (i == 0) { tpu.slot_seen = false; tpu.int0_ack_ns = host_now_ns(); }
        }
        raise_int(i);                    /* next queued frame (spaced, see header) */
        raise_int(i ^ 1);
        return;
    }
    case TPU_GP_SRC0: case TPU_GP_SRC1: case TPU_GP_SRC2: case TPU_GP_SRC3: case TPU_GP_SRC4:
        pmod_src_set(&tpu.gp_src[(a - TPU_GP_SRC0) / 4], v);
        return;
    case TPU_RFSSC_SRC: pmod_src_set(&tpu.rfssc_src, v); return;
    case TPU_OFFSET: case TPU_SKIP: case TPU_CORRECTION:
        if (v && log_once(0x7B10000000000000ull | a))
            LOGD("tpu", "+%02x <- %08x (frame adjust not modelled) pc=%08x", a, v, bus_cur_pc);
        tpu.w[a / 4] = v;
        return;
    default: tpu.w[a / 4] = v; return;
    }
    tpu_update(false);
}

/* trapped accesses: bring the model up to date with the alias page first, then mirror the result back */
static uint32_t tpu_read_trap(void *o, uint32_t off, unsigned size)
{
    tpu_alias_sync();
    uint32_t v = tpu_read(o, off, size);
    if (alias && off < TPU_ALIAS_REGS) alias[off / 4] = alias_mirror[off / 4] = tpu_read(o, off & ~3u, 4);
    return v;
}
static void tpu_write_trap(void *o, uint32_t off, uint32_t val, unsigned size)
{
    tpu_alias_sync();
    tpu_write(o, off, val, size);
    if (alias && off < TPU_ALIAS_REGS) alias[off / 4] = alias_mirror[off / 4] = tpu_read(o, off & ~3u, 4);
}
static const mmio_ops_t tpu_ops = { tpu_read_trap, tpu_write_trap };

/* irqdeliver.c: the guest is entering IRQ n.  The INT1-phase counter starts only when the INT1 handler really runs:
 * at raise time the guest may still be inside the INT0 frame handler (IRQs off; the phone's thread F can be
 * descheduled for ms), whose end guard A0984EEA SExits when the counter reads past 0x876 (phone 2026-12-09). */
void tpu_irq_entry(int n)
{
    int i = n == PMB8876_TPU_INT1_IRQ ? 1 : n == PMB8876_TPU_INT0_IRQ ? 0 : -1;
    if (i >= 0 && getenv("EL71_TPU_TRACE")) LOGI("tpu", "IRQ entry INT%d (backlog %u/%u)", i, tpu.backlog[0], tpu.backlog[1]);
    if (i < 0 || last_int == i) return;
    last_int = i;
    int1_reads = 0;
    if (alias) alias[TPU_COUNTER / 4] = alias_mirror[TPU_COUNTER / 4] = tpu_counter_now();
}

/* gsm/vdsp.c (HLE l1_slot_set): the L1 frame code set its next-frame action; INT1 of this frame may come */
void tpu_l1_slot_set(void)
{
    tpu.slot_seen = true;
    if (tpu.backlog[1] && !(tpu.src[1].value & MOD_SRC_SRR)) raise_int(1);
}

void tpu_order_stats(uint64_t *waited, uint64_t *timeouts, uint64_t *resyncs)
{
    *waited = tpu.waited_slot; *timeouts = tpu.timeout_slot; *resyncs = tpu.resync;
}

/* host-side read-modify-write of SRC0/SRC1 (irqdeliver.c tick hook prologue, M2-T2) */
void tpu_src_or(int i, uint32_t bits)
{
    uint32_t a = i ? TPU_SRC1 : TPU_SRC0;
    tpu_write_trap(NULL, a, tpu_read_trap(NULL, a, 4) | bits, 4);
}

static void tpu_reset(void)
{
    for (int i = 0; i < 2; i++) { htimer_stop(tpu.t_int[i]); pmod_src_reset(&tpu.src[i]); tpu.backlog[i] = 0; tpu.pending[i] = false; }
    tpu.phase = 0;
    tpu.slot_seen = false;
    for (int i = 0; i < 5; i++) pmod_src_reset(&tpu.gp_src[i]);
    pmod_src_reset(&tpu.rfssc_src);
    memset(tpu.w, 0, sizeof tpu.w);
    tpu.overflow = tpu.intr[0] = tpu.intr[1] = tpu.param = 0;
    tpu.gsmclk[0] = tpu.gsmclk[1] = tpu.gsmclk[2] = tpu.K = tpu.L = 0;
    pmod_clc_init(&tpu.clc);
    tpu.enabled = false;
    tpu.freq = 0;
    tpu.frame_ns_x1000 = 0;
    if (alias) { memset((void *)alias, 0, 0x1000); memset(alias_mirror, 0, sizeof alias_mirror); alias_full_done = false; tpu_alias_sync(); }
}

static int tpu_init(void)
{
    pmod_src_init(&tpu.src[0], PMB8876_TPU_INT0_IRQ);
    pmod_src_init(&tpu.src[1], PMB8876_TPU_INT1_IRQ);
    for (int i = 0; i < 5; i++) pmod_src_init(&tpu.gp_src[i], PMB8876_TPU_INT_GP0_IRQ + i);
    pmod_src_init(&tpu.rfssc_src, -1);
    tpu.t_int[0] = htimer_new("tpu-int0", int_cb, (void *)0);
    tpu.t_int[1] = htimer_new("tpu-int1", int_cb, (void *)1);
    tpu.t_catchup[0] = htimer_new("tpu-catchup0", catchup_cb, (void *)0);
    tpu.t_catchup[1] = htimer_new("tpu-catchup1", catchup_cb, (void *)1);
    if (!alias) alias = mem_map_anon(MMIO_ALIAS_TPU, 0x1000, PROT_READ | PROT_WRITE, "tpu-regs-alias");
    tpu_reset();
    vcpu_add_idle_hook(tpu_alias_sync);
    return mmio_map(PMB8876_TPU_BASE, TPU_REGS_SIZE, &tpu_ops, NULL, "tpu");
}

static void tpu_fini(void)
{
    if (tpu.fired[0] || tpu.fired[1])
        LOGI("tpu", "INT0 frames %llu (dropped %llu, backlog %u), INT1 %llu; alias writes applied %llu; order: INT1 waited "
             "for the frame code %llu (timed out %llu), resyncs %llu",
             (unsigned long long)tpu.fired[0], (unsigned long long)tpu.dropped[0], tpu.backlog[0],
             (unsigned long long)tpu.fired[1], (unsigned long long)alias_applied, (unsigned long long)tpu.waited_slot,
             (unsigned long long)tpu.timeout_slot, (unsigned long long)tpu.resync);
}

/* prio < 150: dev/baseband.c maps its TPU fallback only if F6400000 is still free */
EL71_DEVICE(tpu, .init = tpu_init, .reset = tpu_reset, .fini = tpu_fini, .prio = 40);
