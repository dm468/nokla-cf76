/* btpad_hid.c — HID side of the BLE gamepad (btpad.h): Report Map parser (input fields), report decoding into
 * pad_state_t, derived bits (d-pad, triggers, left stick as directions) and the button -> EL71 key map.
 *
 * Xbox Wireless Controller over BLE (firmware 5.x, HOGP; Linux hid-generic / SDL hidapi agree): input report 1,
 * 16 bytes: X, Y (left stick), Z, Rz (right stick) uint16 0..65535; Brake (LT), Accelerator (RT) 10 bits in 16;
 * hat switch 4 bits (1 = up .. 8 = up-left, 0 = centre); buttons 1..15 (1 A, 2 B, 4 X, 5 Y, 7 LB, 8 RB, 11 View,
 * 12 Menu, 13 Xbox, 14 LS, 15 RS; 3, 6, 9, 10 unused); Series controllers: one consumer bit (Record = Share).
 * Older firmware: Xbox button as consumer AC Home in report 2.  The parser reads the real Report Map, so another
 * layout of the same usages works too; without a map the fixed layout above is used. */
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "btpad.h"
#include "input.h"

/* ---------------------------------------------------------------- Report Map */
int padh_parse(const uint8_t *d, unsigned n, padh_map_t *m)
{
    struct glob { uint16_t page; int32_t lmin, lmax; uint32_t rsize, rcount; uint8_t rid; } g = { 0 }, stack[4];
    unsigned sp = 0;
    uint32_t usages[32];
    unsigned nu = 0;
    uint32_t umin = 0, umax = 0;
    bool have_range = false;
    uint16_t off[256];
    memset(m, 0, sizeof *m);
    memset(off, 0, sizeof off);
    for (unsigned i = 0; i < n;) {
        uint8_t b = d[i++];
        if (b == 0xFE) {                                   /* long item */
            if (i + 2 > n) break;
            i += 2u + d[i];
            continue;
        }
        unsigned sz = (b & 3) == 3 ? 4 : (b & 3), type = (b >> 2) & 3, tag = b >> 4;
        if (i + sz > n) break;
        uint32_t u = 0;
        for (unsigned k = 0; k < sz; k++) u |= (uint32_t)d[i + k] << (8 * k);
        int32_t sv = sz == 1 ? (int8_t)u : sz == 2 ? (int16_t)u : (int32_t)u;
        i += sz;
        if (type == 1) {                                   /* global */
            switch (tag) {
            case 0: g.page = (uint16_t)u; break;
            case 1: g.lmin = sv; break;
            case 2: g.lmax = sv; break;
            case 7: g.rsize = u; break;
            case 8: g.rid = (uint8_t)u; m->ids = true; break;
            case 9: g.rcount = u; break;
            case 10: if (sp < 4) stack[sp++] = g; break;
            case 11: if (sp) g = stack[--sp]; break;
            }
            /* "Logical Maximum 65535" written in 2 bytes reads as -1: unsigned when the minimum is not negative */
            if (tag == 2 && sz < 4 && g.lmin >= 0 && g.lmax < 0) g.lmax = (int32_t)u;
        } else if (type == 2) {                            /* local */
            uint32_t full = sz == 4 ? u : ((uint32_t)g.page << 16 | u);
            if (tag == 0 && nu < 32) usages[nu++] = full;
            else if (tag == 1) umin = full, have_range = true;
            else if (tag == 2) umax = full, have_range = true;
        } else if (type == 0) {                            /* main */
            if (tag == 8) {                                /* Input */
                uint16_t *o = &off[g.rid];
                if (!(u & 1) && (u & 2)) {                 /* data, variable */
                    for (uint32_t k = 0; k < g.rcount; k++) {
                        uint32_t us = k < nu ? usages[k] : nu ? usages[nu - 1] : have_range ? umin + k : 0;
                        if (have_range && !nu && umax && us > umax) us = umax;
                        if (us && m->n < PADH_MAXF && g.rsize && g.rsize <= 32) {
                            padh_field_t *f = &m->f[m->n++];
                            f->report_id = g.rid;
                            f->page = (uint16_t)(us >> 16);
                            f->usage = (uint16_t)us;
                            f->bit = (uint16_t)(*o + k * g.rsize);
                            f->size = (uint16_t)g.rsize;
                            f->lmin = g.lmin;
                            f->lmax = g.lmax;
                            f->is_signed = g.lmin < 0;
                        }
                    }
                }
                *o = (uint16_t)(*o + g.rsize * g.rcount);
            }
            nu = 0; have_range = false; umin = umax = 0;  /* locals end at every main item */
        }
    }
    return (int)m->n;
}

static uint32_t bits(const uint8_t *d, unsigned n, unsigned bit, unsigned size)
{
    uint32_t v = 0;
    for (unsigned k = 0; k < size; k++) {
        unsigned b = bit + k;
        if (b / 8 >= n) break;
        if (d[b / 8] >> (b % 8) & 1) v |= 1u << k;
    }
    return v;
}

static int16_t axis(int32_t v, int32_t lmin, int32_t lmax)
{
    if (lmax <= lmin) return 0;
    if (v < lmin) v = lmin;
    if (v > lmax) v = lmax;
    int64_t r = ((int64_t)(v - lmin) * 65535) / (lmax - lmin) - 32768;
    return (int16_t)r;
}

static uint16_t trig(int32_t v, int32_t lmin, int32_t lmax)
{
    if (lmax <= lmin) return 0;
    if (v < lmin) v = lmin;
    if (v > lmax) v = lmax;
    return (uint16_t)(((int64_t)(v - lmin) * 1023) / (lmax - lmin));
}

static const int8_t xbox_btn[16] = {       /* button usage 1..16 -> PADB_ */
    PADB_A, PADB_B, -1, PADB_X, PADB_Y, -1, PADB_LB, PADB_RB, -1, -1, PADB_VIEW, PADB_MENU, PADB_XBOX, PADB_LS,
    PADB_RS, -1,
};

#define RAW_MASK ((1u << PADB_UP) - 1)     /* buttons that come from the report itself (not derived) */

bool padh_decode(const padh_map_t *m, uint8_t rid, const uint8_t *d, unsigned n, pad_state_t *s)
{
    bool known = false;
    uint32_t btn = s->buttons & RAW_MASK;
    if (m && m->n) {
        bool any_rid = false;
        for (unsigned i = 0; i < m->n; i++) if (m->f[i].report_id == rid) { any_rid = true; break; }
        if (any_rid) {
            for (unsigned i = 0; i < m->n; i++) {
                const padh_field_t *f = &m->f[i];
                if (f->report_id != rid || (unsigned)(f->bit + f->size) > n * 8) continue;
                uint32_t raw = bits(d, n, f->bit, f->size);
                int32_t v = (int32_t)raw;
                if (f->is_signed && f->size < 32 && (raw >> (f->size - 1) & 1)) v = (int32_t)(raw | ~0u << f->size);
                if (f->page == 0x01) {
                    switch (f->usage) {
                    case 0x30: s->lx = axis(v, f->lmin, f->lmax); known = true; break;
                    case 0x31: s->ly = axis(v, f->lmin, f->lmax); known = true; break;
                    case 0x32: s->rx = axis(v, f->lmin, f->lmax); known = true; break;
                    case 0x35: s->ry = axis(v, f->lmin, f->lmax); known = true; break;
                    case 0x33: s->rx = axis(v, f->lmin, f->lmax); known = true; break;   /* Rx/Ry layouts */
                    case 0x34: s->ry = axis(v, f->lmin, f->lmax); known = true; break;
                    case 0x39:
                        if (v < f->lmin || v > f->lmax) s->hat = 0;
                        else s->hat = (uint8_t)(v - f->lmin + 1);
                        if (s->hat > 8) s->hat = 0;
                        known = true;
                        break;
                    }
                } else if (f->page == 0x02) {
                    if (f->usage == 0xC5) { s->lt = trig(v, f->lmin, f->lmax); known = true; }
                    else if (f->usage == 0xC4) { s->rt = trig(v, f->lmin, f->lmax); known = true; }
                } else if (f->page == 0x09 && f->usage >= 1 && f->usage <= 16) {
                    int b = xbox_btn[f->usage - 1];
                    if (b >= 0) { btn = (btn & ~(1u << b)) | (raw ? 1u << b : 0); known = true; }
                } else if (f->page == 0x0C) {
                    int b = f->usage == 0x223 ? PADB_XBOX : (f->usage == 0xB2 || f->usage == 0x224) ? PADB_SHARE : -1;
                    if (b >= 0) { btn = (btn & ~(1u << b)) | (raw ? 1u << b : 0); known = true; }
                }
            }
            s->buttons = (s->buttons & ~RAW_MASK) | btn;
            return known;
        }
    }
    /* fixed Xbox BLE layout (report 1, 16 bytes) */
    if (rid > 1 || n < 15) return false;
    s->lx = (int16_t)((d[0] | d[1] << 8) - 32768);
    s->ly = (int16_t)((d[2] | d[3] << 8) - 32768);
    s->rx = (int16_t)((d[4] | d[5] << 8) - 32768);
    s->ry = (int16_t)((d[6] | d[7] << 8) - 32768);
    s->lt = (uint16_t)((d[8] | d[9] << 8) & 0x3FF);
    s->rt = (uint16_t)((d[10] | d[11] << 8) & 0x3FF);
    s->hat = d[12] <= 8 ? d[12] : 0;
    btn = 0;
    uint16_t b16 = (uint16_t)(d[13] | d[14] << 8);
    for (int k = 0; k < 16; k++)
        if ((b16 >> k & 1) && xbox_btn[k] >= 0) btn |= 1u << xbox_btn[k];
    if (n >= 16 && (d[15] & 1)) btn |= 1u << PADB_SHARE;
    s->buttons = (s->buttons & ~RAW_MASK) | btn;
    return true;
}

#define TRIG_ON  400
#define TRIG_OFF 300
#define STICK_ON  16000
#define STICK_OFF 10000

static uint32_t hyst(uint32_t prev, int bit, int v, int on, int off)
{
    bool was = prev >> bit & 1;
    return (was ? v > off : v >= on) ? 1u << bit : 0;
}

void padh_derive(pad_state_t *s, uint32_t prev)
{
    static const uint8_t hat_dirs[9] = { 0, 1, 1 | 8, 8, 2 | 8, 2, 2 | 4, 4, 1 | 4 };   /* up 1 down 2 left 4 right 8 */
    uint32_t b = s->buttons & RAW_MASK;
    uint8_t h = s->hat <= 8 ? hat_dirs[s->hat] : 0;
    if (h & 1) b |= 1u << PADB_UP;
    if (h & 2) b |= 1u << PADB_DOWN;
    if (h & 4) b |= 1u << PADB_LEFT;
    if (h & 8) b |= 1u << PADB_RIGHT;
    b |= hyst(prev, PADB_LT, s->lt, TRIG_ON, TRIG_OFF);
    b |= hyst(prev, PADB_RT, s->rt, TRIG_ON, TRIG_OFF);
    b |= hyst(prev, PADB_SUP, -s->ly, STICK_ON, STICK_OFF);
    b |= hyst(prev, PADB_SDOWN, s->ly, STICK_ON, STICK_OFF);
    b |= hyst(prev, PADB_SLEFT, -s->lx, STICK_ON, STICK_OFF);
    b |= hyst(prev, PADB_SRIGHT, s->lx, STICK_ON, STICK_OFF);
    s->buttons = b;
}

/* ---------------------------------------------------------------- key map */
static const char *const bnames[PADB_COUNT] = {
    "A", "B", "X", "Y", "LB", "RB", "VIEW", "MENU", "XBOX", "LS", "RS", "SHARE", "UP", "DOWN", "LEFT", "RIGHT",
    "LT", "RT", "SUP", "SDOWN", "SLEFT", "SRIGHT",
};

const char *padh_button_name(int b) { return b >= 0 && b < PADB_COUNT ? bnames[b] : "?"; }

static int button_from_name(const char *s)
{
    for (int i = 0; i < PADB_COUNT; i++) if (!strcasecmp(bnames[i], s)) return i;
    if (!strcasecmp(s, "BACK")) return PADB_VIEW;
    if (!strcasecmp(s, "START")) return PADB_MENU;
    if (!strcasecmp(s, "GUIDE") || !strcasecmp(s, "HOME")) return PADB_XBOX;
    return -1;
}

void padh_keymap_default(padh_keymap_t *k)
{
    for (int i = 0; i < PADB_COUNT; i++) k->key[i] = -1;
    k->key[PADB_UP] = k->key[PADB_SUP] = EKEY_NAV_UP;
    k->key[PADB_DOWN] = k->key[PADB_SDOWN] = EKEY_NAV_DOWN;
    k->key[PADB_LEFT] = k->key[PADB_SLEFT] = EKEY_NAV_LEFT;
    k->key[PADB_RIGHT] = k->key[PADB_SRIGHT] = EKEY_NAV_RIGHT;
    k->key[PADB_A] = EKEY_NAV_CENTER;
    k->key[PADB_B] = EKEY_SOFT_RIGHT;                 /* back */
    k->key[PADB_X] = EKEY_5;
    k->key[PADB_Y] = EKEY_HASH;
    k->key[PADB_MENU] = EKEY_SOFT_LEFT;
    k->key[PADB_VIEW] = EKEY_SOFT_RIGHT;
    k->key[PADB_LB] = EKEY_STAR;
    k->key[PADB_RB] = EKEY_HASH;
    /* Xbox button: nothing (never the red key: held = EL71 switch-off) */
}

int padh_keymap_apply(padh_keymap_t *k, const char *spec)
{
    int applied = 0;
    char buf[512];
    if (!spec) return 0;
    while (*spec) {
        size_t l = strcspn(spec, ",;\n\r");
        if (l >= sizeof buf) return -1;
        memcpy(buf, spec, l);
        buf[l] = 0;
        spec += l;
        if (*spec) spec++;
        char *h = strchr(buf, '#');
        if (h && h != buf && h[-1] != '=') *h = 0;           /* comment (but "Y=#" is a key) */
        else if (h == buf) continue;
        char *s = buf;
        while (*s == ' ' || *s == '\t') s++;
        if (!*s) continue;
        char *eq = strchr(s, '=');
        if (!eq) return -1;
        *eq = 0;
        char *v = eq + 1, *e = eq;
        while (e > s && (e[-1] == ' ' || e[-1] == '\t')) *--e = 0;
        while (*v == ' ' || *v == '\t') v++;
        e = v + strlen(v);
        while (e > v && (e[-1] == ' ' || e[-1] == '\t')) *--e = 0;
        int b = button_from_name(s);
        if (b < 0) return -1;
        int key = !strcasecmp(v, "none") || !*v ? -1 : key_from_name(v);
        if (key < 0 && strcasecmp(v, "none") && *v) return -1;
        k->key[b] = key;
        applied++;
    }
    return applied;
}

unsigned padh_keys_for(const padh_keymap_t *k, uint32_t buttons, int *keys, unsigned max)
{
    unsigned n = 0;
    for (int b = 0; b < PADB_COUNT; b++) {
        if (!(buttons >> b & 1) || k->key[b] < 0) continue;
        bool dup = false;
        for (unsigned j = 0; j < n; j++) if (keys[j] == k->key[b]) dup = true;
        if (!dup && n < max) keys[n++] = k->key[b];
    }
    return n;
}
