/* hle_periph.c — small firmware peripheral helpers run in C (M2-T2, DESIGN §3.3 "> ~1000 traps/s -> HLE").
 * Each stub does exactly the MMIO accesses of the original routine, in the same order, through the device models
 * (bus_read/bus_write with bus_host_access set: not counted as traps), and returns what the routine returns.
 * Hot in idle on the Nokia (10 min, before): SCU CHIPID helper ~210/s, GPIO pin helper 3 x ~160/s (L1 RF control
 * pin 107), SCCU sleep-calibration restart 8 x ~60/s and calibration check 4 x ~60/s (A04D7Fxx sleep manager).
 * Bound in patches/hle.tsv (slots 261..264; LCD DIF word 266/267; LCD frame path 269..273, runner slot 498). */
#include "hle.h"
#include "decode.h"
#include "log.h"
#include "gbsdiag.h"

static uint32_t rd(uint32_t a)
{
    uint32_t v = 0;
    if (!bus_read(a, 4, &v) && log_once(0x48504552000000ull | a)) LOGW("hle", "periph: read of wild %08x", a);
    return v;
}
static void wr(uint32_t a, uint32_t v)
{
    if (!bus_write(a, 4, v) && log_once(0x48504557000000ull | a)) LOGW("hle", "periph: write of wild %08x", a);
}
#define BEGIN(r) do { bus_host_access++; bus_cur_pc = (r)->r[14]; bus_cur_lr = (r)->r[14]; } while (0)
#define END() do { bus_host_access--; } while (0)

/* A054872C: r0 = SCU_CHIPID (F4400060) shuffled with the caller's r1 (ARM leaf, clobbers r1/r2) */
static void hle_scu_chipid_fmt(cpu_regs_t *r)
{
    BEGIN(r);
    uint32_t c = rd(0xF4400060u), r1 = r->r[1];
    END();
    r1 = (r1 & 0x00FF0000u) | (c >> 16);
    uint32_t r2 = (c << 8) & 0x00FF0000u;
    r1 = (r1 & ~0x00FF0000u) | r2;
    r1 &= ~0xFF000000u;
    r->r[0] = r1 | (c << 24);
    r->r[1] = r1;
    r->r[2] = r2;
}
HLE_STUB("scu_chipid_fmt", hle_scu_chipid_fmt, 0);

/* A04D1B6C(r0 -, r1 pin, r2 level): idx = ((u8 *)(*(A8D94C80 + 8)))[pin * 4]; reg = F4300020 + 4 * idx;
 * old = reg & 0x200 (DATA); reg = level == 1 ? reg | 0x200 : reg & ~0x200; returns old != 0 */
static void hle_gpio_set_pin(cpu_regs_t *r)
{
    uint32_t tab = *(volatile uint32_t *)(uintptr_t)(*(volatile uint32_t *)0xA04D1BC4u + 8);
    uint32_t idx = *(volatile uint8_t *)(uintptr_t)(tab + (r->r[1] << 2));
    uint32_t a = *(volatile uint32_t *)0xA04D1BCCu + 4 * idx;
    BEGIN(r);
    uint32_t old = rd(a) & 0x200u;
    uint32_t v = rd(a);
    v = r->r[2] == 1 ? v | 0x200u : v & ~0x200u;
    wr(a, v);
    END();
    r->r[0] = old ? 1 : 0;
    r->r[1] = idx;
    r->r[2] = v;
    r->r[3] = *(volatile uint32_t *)0xA04D1BCCu;
}
HLE_STUB("gpio_set_pin", hle_gpio_set_pin, 0);

/* A054ED34: SCCU_SLPCTRL (F460001C) &= ~4, &= ~8, &= ~1, |= 1 (restart the slow-clock calibration) */
static void hle_sccu_cal_restart(cpu_regs_t *r)
{
    static const uint32_t bic[] = { 4, 8, 1 };
    const uint32_t a = 0xF460001Cu;
    BEGIN(r);
    for (unsigned i = 0; i < 3; i++) wr(a, rd(a) & ~bic[i]);
    uint32_t v = rd(a) | 1;
    wr(a, v);
    END();
    r->r[0] = 0xF4600000u;
    r->r[1] = v;
}
HLE_STUB("sccu_cal_restart", hle_sccu_cal_restart, 0);

/* A054ED6C: calibration done?  !(SLPCTRL & 1) && !(SLPCTRL & 0x10) && (REF & 0x800000) && (REF & 0x1FFF) > 16 */
static void hle_sccu_cal_done(cpu_regs_t *r)
{
    const uint32_t sl = 0xF460001Cu, ref = 0xF4600024u;
    uint32_t res = 0;
    BEGIN(r);
    if (!(rd(sl) & 1) && !(rd(sl) & 0x10) && (rd(ref) & 0x800000u) && (rd(ref) & 0x1FFFu) > 16) res = 1;
    END();
    r->r[0] = res;
    r->r[1] = 0xF4600000u;
}
HLE_STUB("sccu_cal_done", hle_sccu_cal_done, 0);

/* A060A604 / A0608AE0: one LCD command / data word through the DIF (r0 = word): RUNCTRL (F7100010) := 0,
 * CSREG (F7100028) |= 1 (command) or &= ~1 (data), RUNCTRL := 1, TXD (F7108000) := r0, then poll STAT (F7100038)
 * bit 0 (busy; the model never sets it).  ~12-14 calls per frame each (6 traps per call): Java/MMI animations
 * at 50-60 frames/s made them ~10 k traps/s.  Returns 0; r1 = F7100000, r2 = F7108000 like the originals. */
static void lcd_dif_word(cpu_regs_t *r, int cmd)
{
    const uint32_t b = 0xF7100000u;
    BEGIN(r);
    wr(b + 0x10, 0);
    uint32_t cs = rd(b + 0x28);
    wr(b + 0x28, cmd ? cs | 1 : cs & ~1u);
    wr(b + 0x10, 1);
    wr(b + 0x8000, r->r[0]);
    for (unsigned i = 0; i < 1000000 && (rd(b + 0x38) & 1); i++) { }
    END();
    r->r[0] = 0;
    r->r[1] = b;
    r->r[2] = b + 0x8000;
}
static void hle_lcd_dif_cmd(cpu_regs_t *r) { lcd_dif_word(r, 1); }
static void hle_lcd_dif_data(cpu_regs_t *r) { lcd_dif_word(r, 0); }
HLE_STUB("lcd_dif_cmd", hle_lcd_dif_cmd, 0);
HLE_STUB("lcd_dif_data", hle_lcd_dif_data, 0);

/* ---- LCD frame path (2026-12-07, slots 269..272): per frame in Java (PC count, JBenchmark) the DIF/DMAC drivers
 * trapped ~190 times: DMA start 7 x ~7.4 packets, DIF command/pixel mode 16/14 x ~3, TC clear 2 x ~8.4.  Each stub
 * replays the original's accesses in order (literals read from the image) and leaves the registers it leaves. ---- */

/* A0608B1C: DIF "command mode" (identity bit mux, BSCONF 1x8): RUNCTRL=0; PERREG &= ~2; CSREG |= 0x10;
 * [*(A0608F04)+0x80] = ~0x60; CSREG &= ~0x60; RUNCTRL=1; RUNCTRL=0; BMREG0..5 = literals A0608F08..; RUNCTRL=1 */
static void hle_dif_cmd_mode(cpu_regs_t *r)
{
    const uint32_t b = 0xF7100000u;
    uint32_t var = *(volatile uint32_t *)0xA0608F04u, lit[6];
    for (unsigned i = 0; i < 6; i++) lit[i] = *(volatile uint32_t *)(uintptr_t)(0xA0608F08u + 4 * i);
    BEGIN(r);
    wr(b + 0x10, 0);
    wr(b + 0x24, rd(b + 0x24) & ~2u);
    wr(b + 0x28, rd(b + 0x28) | 0x10);
    wr(var + 0x80, ~0x60u);
    wr(b + 0x28, rd(b + 0x28) & ~0x60u);
    wr(b + 0x10, 1);
    wr(b + 0x10, 0);
    for (unsigned i = 0; i < 6; i++) wr(b + 0x50 + 4 * i, lit[i]);
    wr(b + 0x10, 1);
    END();
    r->r[0] = 0; r->r[1] = b; r->r[2] = 1; r->r[3] = lit[5]; r->r[12] = 0;
}
HLE_STUB("dif_cmd_mode", hle_dif_cmd_mode, 0);

/* A060ADFC: DIF "pixel mode" (byte-swapping mux, BSCONF 4x8): RUNCTRL=0; CSREG |= 0x10; [*(A0609FD0)+0x80] = ~0x60;
 * CSREG = (CSREG & ~0x60) | 0x60; RUNCTRL=1; RUNCTRL=0; BMREG0..5 = literals A060B23C..; RUNCTRL=1 */
static void hle_dif_pixel_mode(cpu_regs_t *r)
{
    const uint32_t b = 0xF7100000u;
    uint32_t var = *(volatile uint32_t *)0xA0609FD0u, lit[6];
    for (unsigned i = 0; i < 6; i++) lit[i] = *(volatile uint32_t *)(uintptr_t)(0xA060B23Cu + 4 * i);
    BEGIN(r);
    wr(b + 0x10, 0);
    wr(b + 0x28, rd(b + 0x28) | 0x10);
    wr(var + 0x80, ~0x60u);
    wr(b + 0x28, (rd(b + 0x28) & ~0x60u) | 0x60);
    wr(b + 0x10, 1);
    wr(b + 0x10, 0);
    for (unsigned i = 0; i < 6; i++) wr(b + 0x50 + 4 * i, lit[i]);
    wr(b + 0x10, 1);
    END();
    r->r[0] = 0; r->r[1] = b; r->r[2] = 1; r->r[3] = lit[5]; r->r[12] = 0;
}
HLE_STUB("dif_pixel_mode", hle_dif_pixel_mode, 0);

/* A0546F68(r0 = DMAC IRQ number 36..43): TC_CLEAR (DMAC +8) = (TC_CLEAR & ~0xFF) | (1 << ch); returns
 * r0 = *(A0547398) + ch * 20 (channel state), r1 = ch, r2 = the value written, r3 = 1 << ch & 0xFF */
static void hle_dmac_tc_clear(cpu_regs_t *r)
{
    uint32_t ch = r->r[0] - 36, dmac = *(volatile uint32_t *)(uintptr_t)*(volatile uint32_t *)0xA0547394u;
    uint32_t m = (1u << (ch & 31)) & 0xFF;
    BEGIN(r);
    uint32_t v = (rd(dmac + 8) & ~0xFFu) | m;
    wr(dmac + 8, v);
    END();
    r->r[0] = *(volatile uint32_t *)0xA0547398u + ch * 20;
    r->r[1] = ch; r->r[2] = v; r->r[3] = m;
}
HLE_STUB("dmac_tc_clear", hle_dmac_tc_clear, 0);

/* A0547824(r0 = job): push {r4, lr}; r4 = job[8] (channel registers), r3 = job[12] (descriptor); channel SRC, DST,
 * LLI, CONTROL, CONFIG := desc[0], [4], [8], [20], [24]; job->state (u8) = 3; if desc[36] (callback):
 * callback(desc[28], desc[40]); CONFIG |= 1 (enable); pop {r4, pc}.  The LCD jobs' callback is A060B3E8 (DIF DMAE
 * := r1): done in C.  Any other callback (guest code) is entered from here with the push done and lr = runner slot
 * DMA_START_CONT, which does the enable and the pop (r4 = channel survives the callback: callee-saved). */
#define DMA_START_CONT 498   /* runner-reserved slot (hle.h 496..511; 501 = flash.c, 502 = fsimport.c) */
static void dma_start_finish(cpu_regs_t *r)
{
    uint32_t ch = r->r[4];
    BEGIN(r);
    uint32_t v = rd(ch + 16) | 1;
    wr(ch + 16, v);
    END();
    r->r[0] = v;
}
static void hle_dma_start_cont(cpu_regs_t *r)   /* the callback returned: rest of the original + pop {r4, pc} */
{
    dma_start_finish(r);
    uint32_t sp = r->r[13];
    r->r[4] = rd(sp);
    uint32_t pc = rd(sp + 4);
    r->r[13] = sp + 8;
    r->r[14] = 0xA0547874u;   /* lr as the original leaves it (return address of its blx) */
    r->r[15] = pc;
    r->cpsr = (r->cpsr & ~0x20u) | (pc & 1 ? 0x20u : 0);
}
static void hle_dma_start(cpu_regs_t *r)
{
    static bool cont_bound;
    if (!cont_bound) { cont_bound = true; hle_bind_fn(DMA_START_CONT, (void *)hle_dma_start_cont, 0, "<dma_start callback return>"); }
    uint32_t job = r->r[0], ch = rd(job + 8), desc = rd(job + 12);
    BEGIN(r);
    wr(ch + 0, rd(desc + 0));
    wr(ch + 4, rd(desc + 4));
    wr(ch + 8, rd(desc + 8));
    wr(ch + 12, rd(desc + 20));
    uint32_t r1 = rd(desc + 24);
    wr(ch + 16, r1);
    END();
    if (!bus_write(job, 1, 3) && log_once(0x48504553000000ull | job)) LOGW("hle", "dma_start: job %08x not writable", job);
    uint32_t cb = rd(desc + 36);
    if (cb == 0xA060B3E8u) {
        /* the LCD packets' callback is the DIF DMAE setter (slot 273): run it here, no guest round trip */
        uint32_t dif = *(volatile uint32_t *)0xA060A910u;
        BEGIN(r);
        wr(dif + 0xA4, rd(desc + 40));
        END();
        uint32_t r4 = r->r[4];
        r->r[4] = ch;
        dma_start_finish(r);
        r->r[4] = r4;
        r->r[1] = rd(desc + 40); r->r[2] = cb; r->r[3] = desc + 28;
        return;
    }
    if (cb) {
        if (log_once(0x4850455300000001ull)) LOGI("hle", "dma_start: job %08x callback %08x", job, cb);
        uint32_t sp = r->r[13] - 8;
        wr(sp, r->r[4]);          /* push {r4, lr} */
        wr(sp + 4, r->r[14]);
        r->r[13] = sp;
        r->r[0] = rd(desc + 28);
        r->r[1] = rd(desc + 40);
        r->r[2] = cb;
        r->r[3] = desc + 28;      /* ldrne r0, [r3, #28]! */
        r->r[4] = ch;
        r->r[14] = hle_slot_addr(DMA_START_CONT);
        r->r[15] = cb;
        r->cpsr = (r->cpsr & ~0x20u) | (cb & 1 ? 0x20u : 0);
        return;
    }
    uint32_t r4 = r->r[4];
    r->r[4] = ch;
    dma_start_finish(r);
    r->r[4] = r4;
    r->r[1] = r1; r->r[2] = 0; r->r[3] = desc;
}
HLE_STUB("dma_start", hle_dma_start, 0);

/* A060B3E8(r1): DIF DMAE (+A4) := r1; r0 = *(A060A910) (DIF base).  Once per DMA packet. */
static void hle_dif_set_dmae(cpu_regs_t *r)
{
    uint32_t b = *(volatile uint32_t *)0xA060A910u;
    BEGIN(r);
    wr(b + 0xA4, r->r[1]);
    END();
    r->r[0] = b;
}
HLE_STUB("dif_set_dmae", hle_dif_set_dmae, 0);

/* ---- display job queue: drop the redundant "step" message (2026-12-07, crash "HLE-SExit at A009429A") ----
 * The display process 0x9500 (in task BASICMMI) runs the LCD as a state machine (handler A051EE6C, message 0x1843,
 * state byte A8E0B429): 6 = idle, 7 = take the next job from a 15-entry ring, 5 = start the frame DMA -> 20 = wait
 * for the DMA (the LCDDMACB HISR A051E740 sends 0x1843), every other step re-sends 0x1843 to itself; only state 6
 * and the DMA start end a chain of messages.  A051E4C8 (queue a job, under the mutex A8E0B440): idle -> state =
 * the job, else -> into the ring; and in BOTH cases it sends 0x1843 (A051E560: r1 = 0x1843, r0 = 0x9500;
 * A051E568 blx A0094668).  For a busy machine that message is surplus: it either runs the "wait for the DMA" step
 * early (the step then blocks on the DMA semaphore) and the HISR's message later becomes a second chain, so every
 * job queued while busy leaves one more 0x1843 circulating until the ring runs empty and state 6 eats them.  On the
 * real EL71 Java cannot draw a frame inside one frame DMA, so the ring empties every frame.  Here Java (native JIT
 * speed, ~170 frames/s) queues the next frame while the previous DMA runs, the ring never empties, the chains grow
 * by one per frame and after ~500 frames the GBS message pool A8DF6108 (500 blocks) is empty: A009425C formats
 * "%d %04Xh %d ..." (12, 9500h, 497 queued messages, ...) and stops with SExit (svc 2 at A009429A).
 * Stub at A051E560 (2 words: mov r1, fp; mov r0, #0x9500): the busy path (r7 = the state block A8E0B428, set at
 * A051E504; the idle path arrives with r7 = A8E0B428 + 0x78 from A051E5E8) skips the send and goes on at A051E56C
 * (mutex unlock): the machine takes the job from the ring at its next state-7 step anyway (every non-idle state
 * ends in state 7 or in the DMA wait whose HISR message continues the chain), and the "wait for the DMA" step is
 * then only ever run by the HISR's message, as the driver intends.  The idle path sends as before. */
static uint64_t lcd_kick_sent, lcd_kick_skipped, lcd_kick_stale;
static void lcd_kick_stats(void)
{
    if (lcd_kick_sent || lcd_kick_skipped)
        LOGI("hle", "display job queue: %llu kicks sent, %llu surplus kicks dropped (machine in the DMA wait), "
             "%llu sent in the DMA wait (pool not filling)", (unsigned long long)lcd_kick_sent, (unsigned long long)lcd_kick_skipped,
             (unsigned long long)lcd_kick_stale);
}
static void hle_lcd_job_kick(cpu_regs_t *r)
{
    static bool init;
    if (!init) { init = true; at_exit_hook(lcd_kick_stats); }
    uint32_t blk = *(volatile uint32_t *)0xA051E5FCu;     /* A8E0B428 */
    r->r[1] = r->r[11];                                    /* mov r1, fp (= 0x1843) */
    r->r[0] = 0x9500;                                      /* mov r0, #0x9500 */
    /* drop only while the machine waits for the frame DMA (state 20): the HISR's 0x1843 surely continues it.
     * Every other busy state may need this kick: e.g. state 17 (A051EFF0) sets state 7 and returns WITHOUT
     * re-sending (camera viewfinder: dropping the kick there froze the display, 2026-12-07 22:xx). */
    /* ... but only while the surplus is really piling up (2026-12-08): during camera video recording the machine sits
     * in state 20 and the HISR's message does not come, so dropping every kick froze the screen and the Stop key
     * after 0.1..7 s of recording (the camera queues its next frame only after this one).  The pool exhaustion this
     * guards against needs hundreds of circulating messages; normal use keeps ~60-80 blocks of the pool in use. */
    if (r->r[7] == blk && *(volatile uint8_t *)(uintptr_t)(blk + 1) == 20 && gbs_pool_in_use() > 150) {
        lcd_kick_skipped++; r->r[15] = 0xA051E56Cu;
    } else {
        if (r->r[7] == blk && *(volatile uint8_t *)(uintptr_t)(blk + 1) == 20) lcd_kick_stale++;
        lcd_kick_sent++; r->r[15] = 0xA051E568u;
    }
    r->cpsr &= ~0x20u;                                     /* ARM */
}
HLE_STUB("lcd_job_kick", hle_lcd_job_kick, 0);
