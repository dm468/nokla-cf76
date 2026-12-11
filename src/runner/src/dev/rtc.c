/* dev/rtc.c — RTC F4700000 (IRQ 46).  M1-T5 (DESIGN §4.6).  Port of pmb887x-emu rtc.c (GPL-2.0), "unix"
 * counter format (Siemens firmware: CNT = seconds since 1970, REL = 0, its own time zone on top), seeded from
 * CLOCK_REALTIME at reset.  Clock 32768 Hz (/8 with CON.PRE); T14 counts to 0x10000, reload T14.REL, each overflow
 * increments CNT (10/6/6/10-bit sections with carries) and raises T14/RTCn/ALARM requests -> SRC (IRQ 46).
 * Time base host_now_ns() (MONOTONIC or --vtime); T14 overflows are scheduled with an htimer. */
#define _GNU_SOURCE
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "dev.h"
#include "log.h"
#include "timers.h"
#include "decode.h"
#include "pmb_mod.h"

void sublcd_sms(void);          /* sublcd.c: wake the outer display like a key (no-op without --fb) */
void pm_activity(const char *why);   /* dev/pm.c */

#define FRTC 32768u
#define ISNC_ENABLES  (RTC_ISNC_T14IE | RTC_ISNC_RTC0IE | RTC_ISNC_RTC1IE | RTC_ISNC_RTC2IE | RTC_ISNC_RTC3IE | RTC_ISNC_ALARMIE)
#define ISNC_REQUESTS (RTC_ISNC_T14IR | RTC_ISNC_RTC0IR | RTC_ISNC_RTC1IR | RTC_ISNC_RTC2IR | RTC_ISNC_RTC3IR | RTC_ISNC_ALARMIR)
#define ISNRC_REQUESTS (RTC_ISNRC_T14 | RTC_ISNRC_RTC0 | RTC_ISNRC_RTC1 | RTC_ISNRC_RTC2 | RTC_ISNRC_RTC3 | RTC_ISNRC_ALARM)

static struct {
    pmod_clc_t clc;
    pmod_src_t src;
    htimer_t *ht;
    uint32_t ctrl, con, t14, cnt, rel, isnc, alarm;
    uint64_t start;        /* 0 = not running */
    uint64_t overflows;
} rtc;

static uint32_t rfreq(void) { return (rtc.con & RTC_CON_PRE) ? FRTC / 8 : FRTC; }

static void raise_req(uint32_t req)
{
    uint32_t newr = req & ~(rtc.isnc & ISNC_REQUESTS);
    rtc.isnc |= req;
    if (newr & ((rtc.isnc & ISNC_ENABLES) << 1)) {
        rtc.ctrl |= RTC_CTRL_RTCINT;
        pmod_src_update(&rtc.src, 0, MOD_SRC_SETR);
    }
}

static void inc_counter(void)
{
    static const uint8_t sh[] = { 0, 10, 16, 22 }, wd[] = { 10, 6, 6, 10 };
    static const uint32_t rq[] = { RTC_ISNC_RTC0IR, RTC_ISNC_RTC1IR, RTC_ISNC_RTC2IR, RTC_ISNC_RTC3IR };
    bool alarm = rtc.cnt == rtc.alarm;
    uint32_t raised = 0;
    bool carry = true;
    for (int i = 0; i < 4 && carry; i++) {
        uint32_t m = (1u << wd[i]) - 1, v = (rtc.cnt >> sh[i]) & m;
        if (v == m) { v = (rtc.rel >> sh[i]) & m; raised |= rq[i]; }
        else { v++; carry = false; }
        rtc.cnt = (rtc.cnt & ~(m << sh[i])) | (v << sh[i]);
    }
    if (alarm) {
        raised |= RTC_ISNC_ALARMIR;
        /* the EL71 alarm clock / organizer rings now: light the outer display too (flip closed: without sound and
         * vibration the alarm was invisible, phone test 2026-12-11), and keep the system up while it rings */
        LOGI("rtc", "ALARM compare matched (CNT %u)", rtc.cnt);
        sublcd_sms();
        pm_activity("rtc alarm match");
    }
    if (raised) raise_req(raised);
}

static void advance(uint64_t ticks)
{
    uint32_t count = (rtc.t14 & RTC_T14_CNT) >> RTC_T14_CNT_SHIFT, reload = rtc.t14 & RTC_T14_REL;
    if (ticks && (rtc.con & RTC_CON_T14DEC)) { count = (count - 1) & 0xFFFF; rtc.con &= ~RTC_CON_T14DEC; }
    if (ticks && (rtc.con & RTC_CON_T14INC) && count != 0xFFFF) { count++; rtc.con &= ~RTC_CON_T14INC; }
    while (ticks) {
        uint64_t dist = 0x10000 - count;
        if (ticks < dist) { count += (uint32_t)ticks; break; }
        ticks -= dist;
        count = reload;
        rtc.overflows++;
        raise_req(RTC_ISNC_T14IR);
        inc_counter();
    }
    rtc.t14 = reload | (count << RTC_T14_CNT_SHIFT);
}

/* ---- power (pm.c): time the host spent in system suspend ----
 * host_now_ns() is CLOCK_MONOTONIC, which stops while the phone is suspended: all emulated timers (TPU, STM, GPTU,
 * Nucleus ticks) simply pause with the frozen process, in order.  Only the RTC must show the wall clock: the
 * seconds counter jumps by the suspended time (BOOTTIME - MONOTONIC grew), one increment at a time, so an ALARM
 * compare (cnt == alarm) inside the gap still raises its request.  T14 / the sub-second phase stay as they are. */
static uint64_t susp_seen = UINT64_MAX;   /* BOOTTIME - MONOTONIC at the last check (ns) */
static uint64_t susp_frac;                /* suspended ns not yet turned into whole seconds */
uint64_t rtc_suspend_secs;                /* stats: seconds added after suspends */

void rtc_add_suspended_ns(uint64_t ns)
{
    susp_frac += ns;
    uint64_t secs = susp_frac / 1000000000u;
    if (!secs) return;
    susp_frac -= secs * 1000000000u;
    if (secs > 400ull * 86400) secs = 400ull * 86400;
    for (uint64_t i = 0; i < secs; i++) inc_counter();
    rtc_suspend_secs += secs;
    LOGI("rtc", "host was suspended: RTC +%llu s -> CNT %u (alarm %08x)", (unsigned long long)secs, rtc.cnt, rtc.alarm);
}

static void suspend_check(void)
{
    if (g_opts.vtime) return;
    struct timespec b, m;
    if (clock_gettime(CLOCK_BOOTTIME, &b) || clock_gettime(CLOCK_MONOTONIC, &m)) return;
    int64_t d = ((int64_t)b.tv_sec - m.tv_sec) * 1000000000ll + (b.tv_nsec - m.tv_nsec);
    if (d < 0) d = 0;
    if (susp_seen == UINT64_MAX || (uint64_t)d < susp_seen) { susp_seen = (uint64_t)d; return; }
    if ((uint64_t)d - susp_seen >= 100000000u) {     /* ignore clock jitter */
        uint64_t add = (uint64_t)d - susp_seen;
        susp_seen = (uint64_t)d;
        if (rtc.con & RTC_CON_RUN) rtc_add_suspended_ns(add);
    }
}

/* seconds until the ALARM compare matches (cnt == alarm at an increment), -1 if no alarm interrupt is armed */
int64_t rtc_alarm_in_s(void)
{
    if (!(rtc.con & RTC_CON_RUN) || rtc.alarm == 0xFFFFFFFFu || !(rtc.isnc & RTC_ISNC_ALARMIE)) return -1;
    if (rtc.alarm < rtc.cnt) return -1;
    return (int64_t)(rtc.alarm - rtc.cnt) + 1;
}

static void rtc_sync(void)
{
    suspend_check();
    if (!(rtc.con & RTC_CON_RUN)) { rtc.start = 0; htimer_stop(rtc.ht); return; }
    uint64_t now = host_now_ns();
    if (!rtc.start) rtc.start = now;
    uint32_t f = rfreq();
    uint64_t el = (now - rtc.start) * f / 1000000000u;   /* f <= 32768: no overflow for ~17 years */
    if (el) {
        advance(el);
        rtc.start += el * 1000000000u / f;
    }
    uint32_t count = (rtc.t14 & RTC_T14_CNT) >> RTC_T14_CNT_SHIFT;
    uint64_t next = (rtc.con & (RTC_CON_T14DEC | RTC_CON_T14INC)) ? 1 : 0x10000 - count;
    htimer_mod(rtc.ht, rtc.start + (next * 1000000000u + f - 1) / f);
}

static void rtc_cb(void *o) { (void)o; rtc_sync(); }

static uint32_t rtc_read(void *o, uint32_t off, unsigned size)
{
    rtc_sync();
    uint32_t v = 0, a = off & ~3u;
    switch (a) {
    case RTC_CLC: v = pmod_clc_get(&rtc.clc); break;
    case RTC_ID: v = 0xF049C000; break;
    case RTC_CTRL: v = rtc.ctrl; break;
    case RTC_CON: v = rtc.con | RTC_CON_ACCPOS; break;
    case RTC_T14: v = rtc.t14; break;
    case RTC_CNT: v = rtc.cnt; break;
    case RTC_REL: v = rtc.rel; break;
    case RTC_ISNC: v = rtc.isnc; break;
    case RTC_ALARM: v = rtc.alarm; break;
    case RTC_ISNRC: v = 0; break;
    case RTC_SRC: v = pmod_src_get(&rtc.src); break;
    default: if (log_once(0x5254430000000000ull | a)) LOGW("rtc", "read unknown +%02x pc=%08x", a, bus_cur_pc);
    }
    return pmod_rd_sub(v, off, size);
}

static void rtc_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    rtc_sync();
    uint32_t a = off & ~3u, v = pmod_wr_sub(rtc_read(o, a, 4), off, val, size);
    switch (a) {
    case RTC_CLC: pmod_clc_set(&rtc.clc, v); break;
    case RTC_CTRL:
        rtc.ctrl = (rtc.ctrl & (RTC_CTRL_RTCINT | RTC_CTRL_RTCBAD)) |
                   (v & (RTC_CTRL_RTCOUTEN | RTC_CTRL_CLK32KEN | RTC_CTRL_PU32K | RTC_CTRL_CLK_SEL));
        if (v & RTC_CTRL_CLR_RTCINT) rtc.ctrl &= ~RTC_CTRL_RTCINT;
        if (v & RTC_CTRL_CLR_RTCBAD) rtc.ctrl &= ~RTC_CTRL_RTCBAD;
        break;
    case RTC_CON: rtc.con = v & (RTC_CON_RUN | RTC_CON_PRE | RTC_CON_T14DEC | RTC_CON_T14INC); break;
    case RTC_T14: rtc.t14 = v; break;
    case RTC_CNT: rtc.cnt = v; LOGD("rtc", "CNT <- %u pc=%08x", v, bus_cur_pc); break;
    case RTC_REL: rtc.rel = v; break;
    case RTC_ISNC:
        if ((v ^ rtc.isnc) & RTC_ISNC_ALARMIE)
            LOGI("rtc", "ALARM interrupt %s (alarm %u, CNT %u) pc=%08x", v & RTC_ISNC_ALARMIE ? "enabled" : "disabled", rtc.alarm,
                 rtc.cnt, bus_cur_pc);
        rtc.isnc = (v & ISNC_ENABLES) | (rtc.isnc & v & ISNC_REQUESTS);
        break;
    case RTC_ALARM:
        if (v != rtc.alarm) LOGI("rtc", "ALARM <- %u (CNT %u, in %lld s) pc=%08x", v, rtc.cnt, (long long)v - rtc.cnt, bus_cur_pc);
        rtc.alarm = v;
        break;
    case RTC_ISNRC: rtc.isnc &= ~((v & ISNRC_REQUESTS) << 1); break;
    case RTC_SRC: pmod_src_set(&rtc.src, v); break;
    default: if (log_once(0x5254431000000000ull | a)) LOGW("rtc", "write unknown +%02x <- %08x pc=%08x", a, v, bus_cur_pc);
    }
    rtc_sync();
}

static const mmio_ops_t rtc_ops = { rtc_read, rtc_write };

static void rtc_reset(void)
{
    htimer_stop(rtc.ht);
    pmod_clc_init(&rtc.clc);
    pmod_src_reset(&rtc.src);
    rtc.ctrl = 0;
    rtc.con = RTC_CON_RUN | RTC_CON_PRE;
    uint32_t t14s = 0x10000 - rfreq();
    rtc.t14 = (t14s << RTC_T14_CNT_SHIFT) | t14s;
    rtc.rel = 0;
    rtc.cnt = (uint32_t)time(NULL);
    rtc.isnc = 0;
    rtc.alarm = 0xFFFFFFFF;
    rtc.start = 0;
    rtc_sync();
}

static int rtc_init(void)
{
    pmod_src_init(&rtc.src, PMB8876_RTC_IRQ);
    rtc.ht = htimer_new("rtc", rtc_cb, NULL);
    rtc_reset();
    return mmio_map(PMB8876_RTC_BASE, 0x100, &rtc_ops, NULL, "rtc");
}

static void rtc_fini(void) { LOGD("rtc", "CNT %u, T14 overflows %llu", rtc.cnt, (unsigned long long)rtc.overflows); }

EL71_DEVICE(rtc, .init = rtc_init, .reset = rtc_reset, .fini = rtc_fini, .prio = 40);
