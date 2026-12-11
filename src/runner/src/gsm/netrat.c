/* gsm/netrat.c — network data type in EL71's status bar, following the Nokia modem (EL71_GSM=hle, 2026-12-11).
 *
 * Input: the modem's data registration (modem.c, NAS GET_SERVING_SYSTEM every 5 s: ps_attach_state, radio
 * interface, data service capabilities -> MODEM_DATA_*), through a hold filter (netrat_filter_step).
 *
 * EL71 shows GPRS/EDGE inside its signal icon (left of the status bar, FUN_a05c244a, 52x16 pictures): the bars
 * with a "GPRS" or "EDGE" label.  The icon picks one of six pictures (by signal level) from picture-id tables in RAM
 * by the GPRS API's state block A8EF81D8:
 *   +2 u8 GPRS state (IsGPRS A0D38A64: 0 none, 1 attached), +4 u32 EDGE (IsEDGE A0D38A6A: state 1 && +4 != 0);
 *   tables (u16 ids, 6 levels each): attached A8F59504 (A8F5951C / A8F59534 with the second line), EDGE A8F59510
 *   (A8F59528 / A8F59540); GPRS switched off in the EL71 settings (IsGPRSEnabled A0D38AF2) = no label at all.
 * The state block is written only by FUN_a0d84a10(state, edge) (stores, notifies the GAPI subscribers, event 7),
 * called by the GAPI process 40BD (handler A0D38585) for its message 0x25 {w0 state, w1 edge}.  Normally GMM sends
 * it; GMM's radio side does not run here, so the host sends that same message (gsmhle_send) whenever the block
 * differs from the wanted state (checked once a second, so a firmware reset of the block is repaired).
 *
 * G = state 1, E = state 1 + EDGE: the firmware's own pictures.
 * 3G / 4G = state 1 + the attached tables pointed at our pictures: each is the firmware's own "GPRS" picture of
 * that level (decoded from the picture table A1B01958, 12-byte IMGHDR entries, RLE format 0x88/0x8A) with the
 * label redrawn as "3G" / "4G" in the same box and font.  They are served as dynamic pictures (GetPITaddr
 * A0956C1E: ids 0x4E20 + i, i < 0x97, table A8E90174, 0x14 bytes each {u32, IMGHDR {u16 w, u16 h, u32 bpnum,
 * u32 bitmap}, u32 valid = 1}; the firmware uses slot 0 only): ids 0x4EAB..0x4EB0 = 3G, 0x4EB1..0x4EB6 = 4G,
 * RGB565 (bpnum 8, 0xE000 = transparent) in a host page mapped at 0x0F020000.  A slot the firmware holds itself is
 * never touched (that type is then shown as G, logged once).  Leaving 3G/4G restores the stock ids.
 *
 * EL71_NETICON=0: off (nothing is written).  Test knob (PC): EL71_NETICON_FAKE="S:T,S:T,..." = from S seconds
 * after the first tick the modem's type is T (none|G|E|3G|4G).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include "el71.h"
#include "log.h"
#include "mem.h"
#include "modem.h"
#include "gsmhle.h"
#include "netrat.h"

#define GAPI          0x40BD
#define GMM           0x40C5
#define GAPI_STATE    0x0025
#define GPRS_STATE    0xA8EF81D8u     /* +2 u8 state, +4 u32 EDGE */
#define TAB_ATTACHED  0xA8F59504u     /* + 0x18 * line (0 none, 1, 2): 6 u16 picture ids */
#define PIT           0xA1B01958u     /* picture table: {u16 w, u16 h, u32 bpnum, u32 bitmap} */
#define PIT_N         0x6A5u
#define DYN_PIT       0xA8E90174u
#define DYN_FIRST     0x4E20u
#define DYN_N         0x97u
#define ID_BASE       0x4EABu         /* 12 ids: 3G levels 0..5, 4G levels 0..5 */
#define PIX_BASE      0x0F020000u     /* guest-visible host page(s) for the bitmaps */
#define PW            52
#define PH            16
#define PIX_SIZE      (PW * PH * 2)

static const char *const NAME[] = { "none", "G", "E", "3G", "4G" };

static struct {
    int on;                     /* -1 = not read yet */
    unsigned ticks;
    int shown;
    unsigned last_send;
    bool tab_saved, pix_ok, pix_failed;
    uint16_t stock[3][6];       /* original attached tables */
    bool slot_logged[12];
    struct { unsigned at; int t; } fake[16];
    int nfake;
} N = { .on = -1, .shown = MODEM_DATA_NONE };

static inline uint8_t rd8(uint32_t a) { return mem_readable(a, 1) ? *(volatile uint8_t *)(uintptr_t)a : 0; }
static inline uint16_t rd16(uint32_t a) { return mem_readable(a, 2) ? *(volatile uint16_t *)(uintptr_t)a : 0; }
static inline uint32_t rd32(uint32_t a) { return mem_readable(a, 4) ? *(volatile uint32_t *)(uintptr_t)a : 0; }
static inline void wr16(uint32_t a, uint16_t v) { if (mem_readable(a, 2)) *(volatile uint16_t *)(uintptr_t)a = v; }
static inline void wr32(uint32_t a, uint32_t v) { if (mem_readable(a, 4)) *(volatile uint32_t *)(uintptr_t)a = v; }

int netrat_filter_step(netrat_filter_t *f, int data)
{
    if (!f->init) { f->init = true; f->shown = data; f->cand = data; f->held = 0; return f->shown; }
    if (data == f->shown) { f->cand = data; f->held = 0; return f->shown; }
    if (data != f->cand) { f->cand = data; f->held = 1; return f->shown; }
    if (++f->held >= NETRAT_HOLD_S) { f->shown = data; f->held = 0; }
    return f->shown;
}

static int parse_type(const char *s)
{
    for (int i = 0; i < 5; i++) {
        size_t n = strlen(NAME[i]);
        if (!strncmp(s, NAME[i], n) && (s[n] == ',' || !s[n])) return i;
    }
    return !strncmp(s, "LTE", 3) ? MODEM_DATA_4G : MODEM_DATA_NONE;
}

bool netrat_enabled(void)
{
    if (N.on < 0) {
        const char *e = getenv("EL71_NETICON");
        N.on = !e || atoi(e) != 0;
        const char *f = getenv("EL71_NETICON_FAKE");
        while (f && *f && N.nfake < 16) {
            char *end;
            unsigned at = (unsigned)strtoul(f, &end, 10);
            if (*end != ':') break;
            N.fake[N.nfake].at = at;
            N.fake[N.nfake].t = parse_type(end + 1);
            N.nfake++;
            f = strchr(end, ',');
            if (f) f++;
        }
        LOGI("netrat", "status-bar data type %s%s", N.on ? "on" : "off (EL71_NETICON=0)", N.nfake ? " (EL71_NETICON_FAKE)" : "");
    }
    return N.on;
}

/* ---- pictures ---- */

/* the firmware's picture id -> RGB565 52x16 (0xE000 transparent); false if it is not such a picture */
static bool decode_pit(unsigned id, uint16_t *out)
{
    if (id >= PIT_N) return false;
    uint32_t e = PIT + 12u * id;
    uint32_t w = rd16(e), h = rd16(e + 2), bp = rd32(e + 4), p = rd32(e + 8);
    if (w != PW || h != PH || (bp != 0x88 && bp != 0x8A && bp != 8) || p < 0xA0000000u || p >= 0xA4000000u) return false;
    unsigned unit = bp == 0x8A ? 4 : 2, n = 0;
    while (n < PW * PH) {
        if (p + 1 + unit >= 0xA4000000u) return false;
        unsigned cnt = 1, lit = 1;
        if (bp != 8) {
            uint8_t c = rd8(p++);
            if (c & 0x80) cnt = 0x100u - c; else { lit = 0; cnt = c; }
            if (!cnt) return false;
        }
        for (unsigned k = 0; k < cnt && n < PW * PH; k++) {
            uint32_t v = unit == 4 ? rd32(p) : rd16(p);
            uint16_t px = (uint16_t)v;
            if (unit == 4)                       /* ARGB8888 -> RGB565, alpha < 128 = transparent */
                px = (v >> 24) < 0x80 ? 0xE000 : (uint16_t)(((v >> 19) & 0x1F) << 11 | ((v >> 10) & 0x3F) << 5 | ((v >> 3) & 0x1F));
            out[n++] = px;
            if (lit) p += unit;
        }
        if (!lit) p += unit;
    }
    return true;
}

static uint16_t rgb565(uint32_t c) { return (uint16_t)(((c >> 19) & 0x1F) << 11 | ((c >> 10) & 0x3F) << 5 | ((c >> 3) & 0x1F)); }

/* the "GPRS" label box of the stock pictures: x 30..51, y 7..15, fill EEEEEE, text 6A3029 in rows 8..14 (a 4-5 px
 * wide 7-row font); "3G"/"4G" centred in the same box, the stock G glyph */
static void relabel(uint16_t *px, bool lte)
{
    static const char *const D3[7] = { "###.", "...#", "...#", ".##.", "...#", "...#", "###." };
    static const char *const D4[7] = { "..##", ".#.#", "#..#", "#..#", "####", "...#", "...#" };
    static const char *const GG[7] = { ".####", "#....", "#....", "#..##", "#...#", "#...#", ".####" };
    const uint16_t bg = rgb565(0xEEEEEE), fg = rgb565(0x6A3029);
    for (int y = 7; y <= 15; y++)
        for (int x = 30; x <= 51; x++) px[y * PW + x] = bg;
    const char *const *d = lte ? D4 : D3;
    for (int r = 0; r < 7; r++) {
        for (int c = 0; c < 4; c++) if (d[r][c] == '#') px[(8 + r) * PW + 36 + c] = fg;
        for (int c = 0; c < 5; c++) if (GG[r][c] == '#') px[(8 + r) * PW + 41 + c] = fg;
    }
}

static bool make_pictures(void)
{
    if (!mem_readable(PIX_BASE, 12 * PIX_SIZE)) {
        size_t sz = (12 * PIX_SIZE + 0xFFF) & ~0xFFFu;
        if (!mem_map_anon(PIX_BASE, (uint32_t)sz, PROT_READ | PROT_WRITE, "netrat-pics")) return false;
    }
    for (int lvl = 0; lvl < 6; lvl++) {
        uint16_t px[PW * PH];
        if (!decode_pit(N.stock[0][lvl], px)) {
            LOGW("netrat", "stock signal picture %03x (level %d) not decodable: no 3G/4G pictures", N.stock[0][lvl], lvl);
            return false;
        }
        for (int t = 0; t < 2; t++) {
            uint16_t q[PW * PH];
            memcpy(q, px, sizeof q);
            relabel(q, t);
            memcpy((void *)(uintptr_t)(PIX_BASE + (unsigned)(t * 6 + lvl) * PIX_SIZE), q, sizeof q);
        }
    }
    LOGI("netrat", "3G/4G signal pictures made from %03x..%03x", N.stock[0][0], N.stock[0][5]);
    return true;
}

/* dynamic picture k (0..11): ours right now? (an invalid dynamic slot drawn = firmware assert: check before use) */
static uint32_t slot_entry(int k) { return DYN_PIT + 0x14u * (ID_BASE + (unsigned)k - DYN_FIRST); }
static bool slot_is_ours(int k)
{
    uint32_t e = slot_entry(k);
    return rd32(e + 0x10) == 1 && rd32(e + 0xC) == PIX_BASE + (unsigned)k * PIX_SIZE && rd32(e + 4) == (PW | PH << 16) &&
           rd32(e + 8) == 8;
}
static bool slot_ready(int k)
{
    uint32_t e = slot_entry(k);
    if (!mem_readable(e, 0x14)) return false;
    if (slot_is_ours(k)) return true;
    if (rd32(e + 0x10) == 1) {
        if (!N.slot_logged[k]) LOGW("netrat", "dynamic picture %04x is used by the firmware", ID_BASE + k);
        N.slot_logged[k] = true;
        return false;
    }
    wr32(e, 0); wr32(e + 4, PW | PH << 16); wr32(e + 8, 8); wr32(e + 0xC, PIX_BASE + (unsigned)k * PIX_SIZE);
    wr32(e + 0x10, 1);
    return true;
}

/* the three attached tables := ids (or the stock ids) */
static void set_tables(int type)
{
    bool ours = type == MODEM_DATA_3G || type == MODEM_DATA_4G;
    if (ours) {
        int t = type == MODEM_DATA_4G;
        for (int l = 0; l < 6; l++) if (!slot_ready(t * 6 + l)) { ours = false; break; }
        if (ours) {
            for (int line = 0; line < 3; line++)
                for (int l = 0; l < 6; l++) wr16(TAB_ATTACHED + 0x18u * (unsigned)line + 2u * (unsigned)l, (uint16_t)(ID_BASE + t * 6 + l));
            return;
        }
    }
    for (int line = 0; line < 3; line++)
        for (int l = 0; l < 6; l++) {
            uint32_t a = TAB_ATTACHED + 0x18u * (unsigned)line + 2u * (unsigned)l;
            uint16_t v = rd16(a);
            if (v >= ID_BASE && v < ID_BASE + 12) wr16(a, N.stock[line][l]);
        }
}

void netrat_tick(void)
{
    if (!netrat_enabled()) return;
    ++N.ticks;
    if (!N.tab_saved) {
        /* the attached tables as the firmware set them up (ids below the picture count; ours never are) */
        for (int line = 0; line < 3; line++)
            for (int l = 0; l < 6; l++) N.stock[line][l] = rd16(TAB_ATTACHED + 0x18u * (unsigned)line + 2u * (unsigned)l);
        if (N.stock[0][0] == 0 || N.stock[0][0] >= PIT_N) return;   /* not initialised yet */
        N.tab_saved = true;
        LOGI("netrat", "stock 'attached' signal pictures %03x %03x %03x %03x %03x %03x", N.stock[0][0], N.stock[0][1],
             N.stock[0][2], N.stock[0][3], N.stock[0][4], N.stock[0][5]);
    }
    modem_status_t st;
    modem_get_status(&st);
    int data = st.up ? st.data : MODEM_DATA_NONE;
    for (int i = 0; i < N.nfake; i++)
        if (N.ticks >= N.fake[i].at) data = N.fake[i].t;
    static netrat_filter_t flt;
    int shown = netrat_filter_step(&flt, data);
    if ((shown == MODEM_DATA_3G || shown == MODEM_DATA_4G) && !N.pix_ok && !N.pix_failed) {
        N.pix_ok = make_pictures();
        N.pix_failed = !N.pix_ok;
    }
    if (shown != N.shown) LOGI("netrat", "status bar: %s -> %s (modem ps %d, radio if %d)", NAME[N.shown], NAME[shown], st.ps, st.rat);
    N.shown = shown;
    /* pictures first (a 3G/4G type without pictures shows as G), then the firmware's state */
    set_tables(N.pix_ok ? shown : MODEM_DATA_G);
    uint8_t want_state = shown != MODEM_DATA_NONE;
    uint32_t want_edge = shown == MODEM_DATA_E;
    uint8_t cur_state = rd8(GPRS_STATE + 2);
    uint32_t cur_edge = rd32(GPRS_STATE + 4);
    if ((cur_state != want_state || (want_state && (cur_edge != 0) != (want_edge != 0))) && N.ticks - N.last_send >= 3) {
        gsmhle_send(GMM, GAPI, GAPI_STATE, 0, want_state, want_edge, 0);
        N.last_send = N.ticks;
        LOGI("netrat", "GAPI state %u edge %u (was %u/%u)", want_state, want_edge, cur_state, cur_edge);
    }
}
