/* dev/simdd.c — the firmware's SIM device driver API answered by the virtual card (simcard.h, --sim).
 *
 * Same hook points and driver contract as gsmnet/vsim/src/phone.c (ran on a real EL71v45, 2026-11-20):
 *   A057966C SIMDD_PowerOnCard(slot, volt, u8 *atr, max)            slot 284
 *     -> ATR into atr, driver block A8E35D00: +6 slot, +0E u16 ATR length, +0 busy = 0, +1+slot state = 6 (ready),
 *        then the driver's event callback *(A8E35D00+0x20)(slot, 6 = activated, 1, atr_len); returns 0.
 *   A0579944 SIMDD_PerformCommand(slot, cla, ins, p1, [sp] p2, dir, lc, tx, le, rx)   slot 285
 *     -> one T=0 exchange on the card; rx gets the response bytes (dir 1); +6 slot; then FUN_a057a230(sw) = the
 *        driver's own end-of-command path (state 6, event (slot, 0, 1, sw)); returns 0.
 * The callback / end-of-command routine is entered as guest code with lr = runner slot SIMDD_RET (496), which
 * returns 0 to the original caller (the pattern of hle_periph.c dma_start): no nested host->guest call.
 * No card configured: the two replaced instructions of the stock entry are replayed and the stock driver runs
 * against the empty-slot model in dev/cards.c. */
#include <stdio.h>
#include <string.h>
#include "hle.h"
#include "decode.h"
#include "log.h"
#include "simcard.h"
#include "modem.h"
#include "gsmhle.h"
#include <time.h>

#define SIMDD          0xA8E35D00u
#define SIMDD_READY    6
#define EV_ACTIVATED   6
#define FW_CMD_DONE    0xA057A230u    /* ARM */
#define POWERON_RESUME 0xA0579674u    /* SIMDD_PowerOnCard + 8 (ARM) */
#define PERFORM_RESUME 0xA057994Cu    /* SIMDD_PerformCommand + 8 (ARM) */
#define SIMDD_RET      496            /* runner-reserved slot (hle.h) */

static int adn_cb(const uint8_t *r, unsigned len, void *o)
{
    unsigned *c = o;
    int k = simcard_import_adn(r, len);
    c[k == 1 ? 0 : k == 2 ? 1 : k == 0 ? 3 : 2]++;
    return 0;
}

static unsigned n_power, n_cmd;

static uint32_t rd(uint32_t a, unsigned sz)
{
    uint32_t v = 0;
    if (!bus_read(a, sz, &v) && log_once(0x53494D52000000ull | a)) LOGW("sim", "simdd: read of wild %08x", a);
    return v;
}
static void wr(uint32_t a, unsigned sz, uint32_t v)
{
    if (!bus_write(a, sz, v) && log_once(0x53494D57000000ull | a)) LOGW("sim", "simdd: write of wild %08x", a);
}

/* stmdb sp!, {regs} as the stock entry does it (ascending register order from the lowest address) */
static void push_regs(cpu_regs_t *r, uint32_t mask)
{
    unsigned n = __builtin_popcount(mask);
    uint32_t sp = r->r[13] - 4 * n, a = sp;
    for (int i = 0; i < 16; i++)
        if (mask & (1u << i)) { wr(a, 4, r->r[i]); a += 4; }
    r->r[13] = sp;
}

/* enter guest routine fn(a0..a3); when it returns, SIMDD_RET makes the hooked API return 0 to its caller */
static void tail_call(cpu_regs_t *r, uint32_t fn, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3)
{
    uint32_t sp = r->r[13] - 8;
    wr(sp, 4, r->r[14]);          /* the API's return address */
    wr(sp + 4, 4, r->r[4]);       /* keep 8-byte stack alignment; restored as is */
    r->r[13] = sp;
    r->r[0] = a0; r->r[1] = a1; r->r[2] = a2; r->r[3] = a3;
    r->r[14] = hle_slot_addr(SIMDD_RET);
    r->r[15] = fn & ~1u;
    r->cpsr = (r->cpsr & ~0x20u) | (fn & 1 ? 0x20u : 0);
}
static void hle_simdd_ret(cpu_regs_t *r)
{
    uint32_t sp = r->r[13];
    bus_host_access++;
    uint32_t lr = rd(sp, 4);
    r->r[4] = rd(sp + 4, 4);
    bus_host_access--;
    r->r[13] = sp + 8;
    r->r[0] = 0;
    r->r[14] = lr;
    r->r[15] = lr & ~1u;
    r->cpsr = (r->cpsr & ~0x20u) | (lr & 1 ? 0x20u : 0);
}

static void bind_ret(void)
{
    static bool bound;
    if (!bound) { bound = true; hle_bind_fn(SIMDD_RET, (void *)hle_simdd_ret, 0, "<simdd callback return>"); }
}

static void hle_simdd_power_on(cpu_regs_t *r)
{
    uint32_t slot = r->r[0], atr = r->r[2], max = r->r[3];
    bus_host_access++;
    bus_cur_pc = bus_cur_lr = r->r[14];
    if (!simcard_present()) {                 /* stock: stmdb sp!, {r4-r8, r10, r11, lr}; mov r5, r0 */
        if (n_power++ < 4) LOGI("sim", "PowerOnCard(%u, %u, %08x, %u) lr=%08x sp=%08x cpsr=%08x: no virtual card, stock driver",
                                r->r[0], r->r[1], r->r[2], r->r[3], r->r[14], r->r[13], r->cpsr);
        push_regs(r, 0x4DF0);
        r->r[5] = r->r[0];
        r->r[15] = POWERON_RESUME;
        r->cpsr &= ~0x20u;                    /* ARM (the frame keeps the Thumb caller's T bit) */
        bus_host_access--;
        return;
    }
    bind_ret();
    if (simcard_wants_modem_plmn()) {           /* imsi=modem: wait up to 3 s for the bridge's first status */
        modem_status_t st;
        for (int i = 0; i < 60; i++) {
            modem_get_status(&st);
            if (!st.up || (st.mcc && st.mcc < 1000)) break;
            struct timespec ts = { 0, 50000000 };
            nanosleep(&ts, NULL);
        }
        if (st.up && st.mcc && st.mcc < 1000) {
            char imsi[16];
            unsigned ml = st.mnc_len ? st.mnc_len : 2;
            snprintf(imsi, sizeof imsi, "%03u%0*u", st.mcc, (int)ml, st.mnc);
            while (strlen(imsi) < 14) strcat(imsi, "0");
            strcat(imsi, "1");
            simcard_set_imsi(imsi, ml);
            if (st.spn[0]) simcard_set_spn(st.spn);   /* the real card's service provider name (an MVNO's brand) */
            LOGI("sim", "virtual SIM home network = the Nokia's: %03u-%0*u (test MSIN)", st.mcc, (int)ml, st.mnc);
        } else LOGW("sim", "imsi=modem: no network from the modem bridge, default IMSI kept");
    }
    if (simcard_wants_modem_adn()) {             /* adn=modem: the real SIM's contacts (read only), once per run */
        static bool done;
        if (!done) {
            done = true;
            struct { unsigned imported, dup, full, empty; } c = { 0, 0, 0, 0 };
            int n = modem_read_adn(adn_cb, &c, 250);
            if (n >= 0) LOGI("sim", "phonebook from the real SIM: %d records (%u empty), %u copied, %u already there, %u no room",
                             n, c.empty, c.imported, c.dup, c.full);
            else LOGW("sim", "adn=modem: the real SIM's phonebook could not be read");
        }
    }
    if (gsmhle_on()) gsmrr_sim_power_on();      /* EL71_GSM=hle: LOCI = the host RR's cell (gsm/gsmrr.c) */
    uint8_t a[33];
    unsigned n = simcard_reset(a, max && max < sizeof a ? max : sizeof a);
    for (unsigned i = 0; i < n; i++) wr(atr + i, 1, a[i]);
    wr(SIMDD + 6, 1, slot & 0xFF);
    wr(SIMDD + 0x0E, 2, n);
    wr(SIMDD + 0, 1, 0);
    wr(SIMDD + 1 + (slot & 3), 1, SIMDD_READY);
    uint32_t cb = rd(SIMDD + 0x20, 4);
    bus_host_access--;
    if (n_power++ < 8) LOGI("sim", "PowerOnCard slot %u: virtual card, ATR %u bytes, callback %08x", slot, n, cb);
    if (!cb) { r->r[0] = 0; return; }
    tail_call(r, cb, slot, EV_ACTIVATED, 1, n);
}

static void hle_simdd_perform(cpu_regs_t *r)
{
    bus_host_access++;
    bus_cur_pc = bus_cur_lr = r->r[14];
    if (!simcard_present()) {                 /* stock: stmdb sp!, {r0-r8, r10, r11, lr}; mov r6, r0 */
        push_regs(r, 0x4DFF);
        r->r[6] = r->r[0];
        r->r[15] = PERFORM_RESUME;
        r->cpsr &= ~0x20u;
        bus_host_access--;
        return;
    }
    bind_ret();
    uint32_t sp = r->r[13];
    uint32_t slot = r->r[0], p2 = rd(sp, 4), dir = rd(sp + 4, 4), lc = rd(sp + 8, 4), tx = rd(sp + 12, 4);
    uint32_t le = rd(sp + 16, 4), rx = rd(sp + 20, 4);
    uint8_t hdr[5] = { (uint8_t)r->r[1], (uint8_t)r->r[2], (uint8_t)r->r[3], (uint8_t)p2, (uint8_t)(dir ? le : lc) };
    uint8_t in[256], out[260];
    unsigned nin = dir ? 0 : ((lc & 0xFF) ? (lc & 0xFF) : 256), nout = 0;
    if (!dir && !tx) nin = 0;
    for (unsigned i = 0; i < nin; i++) in[i] = (uint8_t)rd(tx + i, 1);
    uint16_t sw = simcard_apdu(hdr, nin ? in : NULL, out, &nout);
    if (dir == 1 && rx) {
        unsigned want = (le & 0xFF) ? (le & 0xFF) : 256;
        for (unsigned i = 0; i < nout && i < want; i++) wr(rx + i, 1, out[i]);
    }
    wr(SIMDD + 6, 1, slot & 0xFF);
    bus_host_access--;
    if (n_cmd++ < 400) LOGD("sim", "APDU %02x %02x %02x %02x %02x dir %u -> %04x (%u bytes)", hdr[0], hdr[1], hdr[2], hdr[3], hdr[4], dir, sw, nout);
    tail_call(r, FW_CMD_DONE, sw, 0, 0, 0);
}

HLE_STUB("simdd_power_on", hle_simdd_power_on, 0);
HLE_STUB("simdd_perform", hle_simdd_perform, 0);

void simdd_report(void)
{
    unsigned ap, up;
    simcard_stats(&ap, &up);
    if (simcard_present()) LOGI("sim", "virtual card: %u power-ons, %u APDUs, %u updates", n_power, ap, up);
    simcard_save();
}
