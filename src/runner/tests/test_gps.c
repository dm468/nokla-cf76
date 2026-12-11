/* tests/test_gps.c — dev/gps.c: QMI LOC position / SV-info parsing (message layouts as captured on the Nokia
 * 2780 on 2026-12-11, coordinates replaced), the rsvc 0x800 ops on a fake transport: start / stop, fix vs. coarse
 * report, satellites sorted with "used" flags, pause / resume from pm (gps_pm_idle), keep-alive timeout, bad
 * handles / pointers.  `make test TESTS=gps` */
#include <string.h>
#include "test.h"
#include "rsvc.h"
#include "gps.h"
#include "timers.h"

#define REQ 0xA8C00000u
#define BUF 0xA8C10000u
#define P(a) ((void *)(uintptr_t)(a))

static int32_t call(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3)
{
    cpu_regs_t r;
    memset(&r, 0, sizeof r);
    r.r[0] = op, r.r[1] = a1, r.r[2] = a2, r.r[3] = a3;
    rsvc_call(&r);
    return (int32_t)r.r[0];
}

/* message builder: 7-byte QMI header + TLVs */
static uint8_t mb[1024];
static unsigned mn;
static void m_begin(uint8_t type, uint16_t txn, uint16_t msg) { mb[0] = type; mb[1] = (uint8_t)txn; mb[2] = (uint8_t)(txn >> 8); mb[3] = (uint8_t)msg; mb[4] = (uint8_t)(msg >> 8); mn = 7; }
static void m_tlv(uint8_t t, const void *v, unsigned l) { mb[mn] = t; mb[mn + 1] = (uint8_t)l; mb[mn + 2] = (uint8_t)(l >> 8); memcpy(mb + mn + 3, v, l); mn += 3 + l; }
static void m_u32(uint8_t t, uint32_t v) { m_tlv(t, &v, 4); }
static void m_f(uint8_t t, float v) { m_tlv(t, &v, 4); }
static void m_d(uint8_t t, double v) { m_tlv(t, &v, 8); }
static void m_end(void) { mb[5] = (uint8_t)(mn - 7); mb[6] = (uint8_t)((mn - 7) >> 8); }

static void pos_report(uint32_t status, uint32_t tech)
{
    m_begin(4, 9, 0x24);
    m_u32(0x01, status);
    uint8_t sid = 1;
    m_tlv(0x02, &sid, 1);
    m_d(0x10, 51.5007292);
    m_d(0x11, -0.1246254);
    m_f(0x12, 4.5f);
    m_f(0x18, 1.25f);
    m_f(0x1A, 85.0f);
    m_f(0x1B, 38.4f);
    m_f(0x1C, 7.0f);
    m_f(0x20, -90.0f);
    m_u32(0x23, tech);
    float dop[3] = { 1.8f, 0.9f, 1.5f };
    m_tlv(0x24, dop, 12);
    uint64_t utc = 1797000000123ull;
    m_tlv(0x25, &utc, 8);
    uint8_t used[7] = { 3, 5, 0, 12, 0, 70, 0 };    /* GPS 5, 12, GLONASS 70 */
    m_tlv(0x2C, used, 7);
    m_end();
}

static void sv_entry(uint8_t *e, uint32_t sys, uint16_t id, uint32_t st, float el, float az, float snr)
{
    uint32_t vm = 0x9B | 0x20 | 0x40;
    memcpy(e, &vm, 4); memcpy(e + 4, &sys, 4); e[8] = (uint8_t)id; e[9] = (uint8_t)(id >> 8); e[10] = 0;
    memcpy(e + 11, &st, 4); e[15] = 1; memcpy(e + 16, &el, 4); memcpy(e + 20, &az, 4); memcpy(e + 24, &snr, 4);
}

static void sv_report(void)
{
    uint8_t l[1 + 4 * 28];
    l[0] = 4;
    sv_entry(l + 1, 1, 5, 2, 45.0f, 120.0f, 31.5f);
    sv_entry(l + 29, 1, 12, 2, 10.0f, 359.7f, 40.2f);
    sv_entry(l + 57, 5, 70, 2, 60.0f, 10.0f, 22.0f);
    sv_entry(l + 85, 1, 8, 1, 0, 0, 0);            /* searched, not heard */
    m_begin(4, 10, 0x25);
    uint8_t aa = 0;
    m_tlv(0x01, &aa, 1);
    m_tlv(0x10, l, sizeof l);
    m_end();
}

TEST(gps_parse)
{
    rsvc_gps_t f;
    uint16_t used[80];
    int nu = -1;
    memset(&f, 0, sizeof f);
    pos_report(1, 2);                               /* in progress, cell estimate: not a fix */
    CHECK_EQ(gps_parse_position(mb + 7, mn - 7, &f, used, &nu), 0);
    pos_report(0, 1);
    CHECK_EQ(gps_parse_position(mb + 7, mn - 7, &f, used, &nu), 1);
    CHECK_EQ(f.lat_e7, 515007292);
    CHECK_EQ((uint32_t)f.lon_e7, (uint32_t)-1246254);
    CHECK_EQ(f.alt_cm, 3840);
    CHECK_EQ(f.alt_ell_cm, 8500);
    CHECK_EQ(f.speed_cms, 125);
    CHECK_EQ(f.course_cdeg, 27000);
    CHECK_EQ(f.hacc_cm, 450);
    CHECK_EQ(f.vacc_cm, 700);
    CHECK_EQ(f.pdop_x100, 180);
    CHECK_EQ(f.hdop_x100, 90);
    CHECK_EQ(f.utc_ms_lo | (uint64_t)f.utc_ms_hi << 32, 1797000000123ull);
    CHECK_EQ(f.tech, RSVC_GPST_SAT);
    CHECK_EQ(nu, 3);
    CHECK_EQ(used[2], 70);
    CHECK_EQ(f.sats_used, 3);
    CHECK_EQ(f.valid, 0x1FF);
    /* the phone's capture: SV info with one GPS satellite (valid mask 0x9B: no elevation / azimuth), SNR 28.7 */
    static const uint8_t cap[] = { 0x01, 0x01, 0x00, 0x00, 0x10, 0x1d, 0x00, 0x01, 0x9b, 0x00, 0x00, 0x00, 0x01, 0x00,
        0x00, 0x00, 0x08, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x9a, 0x99, 0xe5, 0x41 };
    rsvc_gps_sat_t s[8];
    CHECK_EQ(gps_parse_sv_info(cap, sizeof cap, s, 8), 1);
    CHECK_EQ(s[0].svid, 8);
    CHECK_EQ(s[0].system, RSVC_GNSS_GPS);
    CHECK_EQ(s[0].snr_x10, 287);
    CHECK_EQ(s[0].flags, RSVC_SAT_TRACKED);
    CHECK_EQ((uint8_t)s[0].elev, (uint8_t)-128);
    CHECK_EQ(s[0].azim, 0xFFFF);
    CHECK_EQ(gps_parse_sv_info(cap, 20, s, 8), -1);         /* truncated TLV */
    CHECK_EQ(gps_parse_sv_info(cap, 4, s, 8), -1);
}

TEST(gps_session)
{
    uint16_t sent[32];
    uint64_t t = host_now_ns();
    gps_test_mode(true);
    rsvc_gps_t *g = P(REQ);
    CHECK_EQ(call(RSVC_GPS_GET, 1, REQ, 0), -RSVC_EBADF);
    int h = call(RSVC_GPS_OPEN, 0, 0, 0);
    CHECK_EQ(h, 1);
    int n = gps_test_sent(sent, 32);
    CHECK_EQ(n, 2);
    CHECK_EQ(sent[0], 0x21);
    CHECK_EQ(sent[1], 0x22);
    memset(g, 0xAA, sizeof *g);
    g->size = sizeof *g;
    CHECK_EQ(call(RSVC_GPS_GET, h, REQ, 0), RSVC_GPS_ST_STARTING);
    CHECK_EQ(g->fix_age_ms, 0xFFFFFFFFu);
    CHECK_EQ(g->valid, 0);
    CHECK_EQ(g->reserved[0], 0);
    /* START response ok -> SEARCH */
    m_begin(2, gps_test_start_txn(), 0x22);
    uint8_t ok[4] = { 0 };
    m_tlv(0x02, ok, 4);
    m_end();
    gps_test_feed(mb, mn, t);
    CHECK_EQ(gps_test_engine(), 2);
    CHECK_EQ(call(RSVC_GPS_GET, h, REQ, 0), RSVC_GPS_ST_SEARCH);
    pos_report(1, 2);
    gps_test_feed(mb, mn, t);
    CHECK_EQ(call(RSVC_GPS_GET, h, REQ, 0), RSVC_GPS_ST_SEARCH);
    CHECK_EQ(g->valid, 0);
    sv_report();
    gps_test_feed(mb, mn, t);
    pos_report(0, 1);
    gps_test_feed(mb, mn, host_now_ns());
    CHECK_EQ(call(RSVC_GPS_GET, h, REQ, 0), RSVC_GPS_ST_FIX);
    CHECK_EQ(g->lat_e7, 515007292);
    CHECK_EQ(g->fixes, 1);
    CHECK(g->ttff_ms >= 1);
    CHECK_EQ(g->sats_view, 3);
    CHECK_EQ(g->sats_known, 4);
    CHECK_EQ(g->sats_used, 3);
    CHECK(g->fix_age_ms < 1000);
    /* a smaller (older) struct: only its size is written */
    memset(P(REQ + 0x100), 0x55, 64);
    *(uint32_t *)P(REQ + 0x100) = 12;
    CHECK_EQ(call(RSVC_GPS_GET, h, REQ + 0x100, 0), RSVC_GPS_ST_FIX);
    CHECK_EQ(*(uint32_t *)P(REQ + 0x10C), 0x55555555u);
    CHECK_EQ(call(RSVC_GPS_GET, h, 0x1000, 0), -RSVC_EFAULT);
    /* satellites: strongest first, used flags */
    rsvc_gps_sat_t *s = P(BUF);
    CHECK_EQ(call(RSVC_GPS_SATS, h, BUF, 64), 4);
    CHECK_EQ(s[0].svid, 12);
    CHECK_EQ(s[0].snr_x10, 402);
    CHECK_EQ(s[0].azim, 0);                        /* 359.7 rounds to 360 = 0 */
    CHECK_EQ(s[0].flags, RSVC_SAT_USED | RSVC_SAT_TRACKED | RSVC_SAT_EPH);
    CHECK_EQ(s[1].svid, 5);
    CHECK_EQ(s[1].elev, 45);
    CHECK_EQ(s[2].svid, 70);
    CHECK_EQ(s[2].system, RSVC_GNSS_GLONASS);
    CHECK_EQ(s[3].svid, 8);
    CHECK_EQ(s[3].flags & (RSVC_SAT_USED | RSVC_SAT_TRACKED), 0);
    CHECK_EQ(call(RSVC_GPS_SATS, h, BUF, 2), 2);
    CHECK_EQ(call(RSVC_GPS_SATS, h, 0x1000, 2), -RSVC_EFAULT);
    /* pm: idle -> STOP at once, PAUSED; busy -> START again */
    gps_pm_idle(true);
    n = gps_test_sent(sent, 32);
    CHECK_EQ(n, 1);
    CHECK_EQ(sent[0], 0x23);
    CHECK_EQ(call(RSVC_GPS_GET, h, REQ, 0), RSVC_GPS_ST_PAUSED);
    CHECK_EQ(g->run_ms, 0);
    CHECK_EQ(g->sats_known, 0);                    /* nothing heard while stopped */
    CHECK_EQ(call(RSVC_GPS_SATS, h, BUF, 64), 0);
    CHECK_EQ(g->lat_e7, 515007292);                /* the last fix stays */
    pos_report(0, 1);                              /* a late report after STOP: ignored */
    gps_test_feed(mb, mn, host_now_ns());
    CHECK_EQ(g->fixes, 1);
    gps_pm_idle(false);
    n = gps_test_sent(sent, 32);
    CHECK_EQ(n, 2);
    CHECK_EQ(sent[1], 0x22);
    CHECK_EQ(call(RSVC_GPS_GET, h, REQ, 0), RSVC_GPS_ST_STARTING);
    CHECK_EQ(g->ttff_ms, 0);
    /* a second session; closing one keeps the engine, closing both stops it */
    int h2 = call(RSVC_GPS_OPEN, 0, 0, 0);
    CHECK_EQ(h2, 2);
    CHECK_EQ(gps_test_sent(sent, 32), 0);
    CHECK_EQ(call(RSVC_GPS_CLOSE, h2, 0, 0), 0);
    CHECK_EQ(call(RSVC_GPS_CLOSE, h2, 0, 0), -RSVC_EBADF);
    CHECK_EQ(gps_test_sent(sent, 32), 0);
    /* keep-alive: no GET for 15 s -> closed, engine stopped */
    gps_test_tick(host_now_ns() + 16000000000ull);
    n = gps_test_sent(sent, 32);
    CHECK_EQ(n, 1);
    CHECK_EQ(sent[0], 0x23);
    CHECK_EQ(call(RSVC_GPS_GET, h, REQ, 0), -RSVC_EBADF);
    /* limits */
    for (int i = 0; i < RSVC_GPS_MAX_SESSIONS; i++) CHECK_EQ(call(RSVC_GPS_OPEN, 0, 0, 0), i + 1);
    CHECK_EQ(call(RSVC_GPS_OPEN, 0, 0, 0), -RSVC_EMFILE);
    for (int i = 0; i < RSVC_GPS_MAX_SESSIONS; i++) CHECK_EQ(call(RSVC_GPS_CLOSE, i + 1, 0, 0), 0);
    n = gps_test_sent(sent, 32);
    CHECK_EQ(sent[n - 1], 0x23);
    CHECK_EQ(call(0x8FF, 0, 0, 0), -RSVC_ENOSYS);
    gps_test_mode(false);
}
