/* tests/test_btpad.c — BLE gamepad (btpad.h): AES / RPA, KaiOS config, Report Map + report decoding, key map,
 * HCI multiplexer (event absorption, NOCP split by handle, EL71 command patching), the LE connect -> encrypt ->
 * GATT -> notification path against a scripted controller, and rsvc 0x600. */
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "test.h"
#include "btpad.h"
#include "input.h"
#include "rsvc_proto.h"

/* ---- AES-128 (FIPS-197 C.1) and ah() (Core v5.x Vol 3 Part H D.7: IRK ec02..9b, prand 708194 -> hash 0dfbaa) ---- */
TEST(btpad_aes_rpa)
{
    static const uint8_t k[16] = { 0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0a,0x0b,0x0c,0x0d,0x0e,0x0f };
    static const uint8_t p[16] = { 0x00,0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,0x99,0xaa,0xbb,0xcc,0xdd,0xee,0xff };
    static const uint8_t c[16] = { 0x69,0xc4,0xe0,0xd8,0x6a,0x7b,0x04,0x30,0xd8,0xcd,0xb7,0x80,0x70,0xb4,0xc5,0x5a };
    uint8_t o[16];
    btpad_aes128(k, p, o);
    CHECK(!memcmp(o, c, 16));
    static const uint8_t irk_msb[16] = { 0xec,0x02,0x34,0xa3,0x57,0xc8,0xad,0x05,0x34,0x10,0x10,0xa6,0x0a,0x39,0x7d,0x9b };
    uint8_t irk[16], a[6];
    for (int i = 0; i < 16; i++) irk[i] = irk_msb[15 - i];
    const uint8_t pr[3] = { 0x94, 0x81, 0x70 };
    btpad_rpa(irk, pr, a);
    CHECK_EQ(a[0], 0xaa); CHECK_EQ(a[1], 0xfb); CHECK_EQ(a[2], 0x0d);
    CHECK_EQ(a[3], 0x94); CHECK_EQ(a[4], 0x81); CHECK_EQ(a[5], 0x70);
}

static const char *write_conf(void)
{
    static char path[64];
    snprintf(path, sizeof path, "/tmp/btpad-test-%d.conf", (int)getpid());
    FILE *f = fopen(path, "w");
    fputs("[Adapter]\nAddress = 02:00:00:00:00:03\nLE_LOCAL_KEY_IRK = 00112233445566778899aabbccddeeff\n\n"
          "[11:22:33:44:55:66]\nName = Headset\nDevType = 1\n\n"
          "[02:11:22:33:44:55]\nName = Xbox Wireless Controller\nDevType = 2\nAddrType = 0\n"
          "LE_KEY_PENC = c8f1e2d3c4b5a6978877665544332211000000000000000000000110\n"
          "Service = 00001812-0000-1000-8000-00805f9b34fb \n", f);
    fclose(f);
    return path;
}

TEST(btpad_config)
{
    const char *p = write_conf();
    CHECK_EQ(btpad_load_config(p, NULL, 0), 1);
    CHECK_EQ(btpad_load_config(p, "11:22:33:44:55:66", 0), 0);        /* no LTK */
    CHECK_EQ(btpad_load_config("/nonexistent", NULL, 0), 0);
    unlink(p);
}

/* Report Map of the Xbox Wireless Controller (BLE, firmware 5.x), the gamepad part */
static const uint8_t xbox_map[] = {
    0x05,0x01, 0x09,0x05, 0xa1,0x01, 0x85,0x01,
    0x09,0x01, 0xa1,0x00, 0x09,0x30, 0x09,0x31, 0x15,0x00, 0x27,0xff,0xff,0x00,0x00, 0x95,0x02, 0x75,0x10, 0x81,0x02, 0xc0,
    0x09,0x01, 0xa1,0x00, 0x09,0x32, 0x09,0x35, 0x15,0x00, 0x27,0xff,0xff,0x00,0x00, 0x95,0x02, 0x75,0x10, 0x81,0x02, 0xc0,
    0x05,0x02, 0x09,0xc5, 0x15,0x00, 0x26,0xff,0x03, 0x95,0x01, 0x75,0x0a, 0x81,0x02,
    0x15,0x00, 0x25,0x00, 0x75,0x06, 0x95,0x01, 0x81,0x03,
    0x05,0x02, 0x09,0xc4, 0x15,0x00, 0x26,0xff,0x03, 0x95,0x01, 0x75,0x0a, 0x81,0x02,
    0x15,0x00, 0x25,0x00, 0x75,0x06, 0x95,0x01, 0x81,0x03,
    0x05,0x01, 0x09,0x39, 0x15,0x01, 0x25,0x08, 0x35,0x00, 0x46,0x3b,0x01, 0x66,0x14,0x00, 0x75,0x04, 0x95,0x01, 0x81,0x42,
    0x75,0x04, 0x95,0x01, 0x15,0x00, 0x25,0x00, 0x35,0x00, 0x45,0x00, 0x65,0x00, 0x81,0x03,
    0x05,0x09, 0x19,0x01, 0x29,0x0f, 0x15,0x00, 0x25,0x01, 0x75,0x01, 0x95,0x0f, 0x81,0x02,
    0x15,0x00, 0x25,0x00, 0x75,0x01, 0x95,0x01, 0x81,0x03,
    0x05,0x0c, 0x0a,0xb2,0x00, 0x15,0x00, 0x25,0x01, 0x95,0x01, 0x75,0x01, 0x81,0x02,
    0x15,0x00, 0x25,0x00, 0x75,0x07, 0x95,0x01, 0x81,0x03,
    0xc0,
};

static void mkreport(uint8_t *r, uint16_t lx, uint16_t ly, uint16_t lt, uint16_t rt, uint8_t hat, uint16_t btn, int share)
{
    memset(r, 0, 16);
    r[0] = (uint8_t)lx; r[1] = lx >> 8; r[2] = (uint8_t)ly; r[3] = ly >> 8;
    r[4] = 0x00; r[5] = 0x80; r[6] = 0x00; r[7] = 0x80;
    r[8] = (uint8_t)lt; r[9] = lt >> 8; r[10] = (uint8_t)rt; r[11] = rt >> 8;
    r[12] = hat; r[13] = (uint8_t)btn; r[14] = btn >> 8; r[15] = (uint8_t)share;
}

TEST(btpad_hid_decode)
{
    padh_map_t m;
    CHECK(padh_parse(xbox_map, sizeof xbox_map, &m) >= 9);
    CHECK(m.ids);
    uint8_t r[16];
    /* A (bit 0) + View (button 11 = bit 10) + Menu (bit 11), hat right (3), LT full, stick left-up */
    mkreport(r, 0x0000, 0x0000, 1023, 100, 3, 0x0001 | 0x0400 | 0x0800, 1);
    for (int pass = 0; pass < 2; pass++) {
        pad_state_t s = { 0 };
        CHECK(padh_decode(pass ? NULL : &m, 1, r, 16, &s));
        padh_derive(&s, 0);
        CHECK_EQ(s.lx, -32768); CHECK_EQ(s.ly, -32768); CHECK_EQ(s.rx, 0); CHECK_EQ(s.ry, 0);
        CHECK_EQ(s.lt, 1023); CHECK_EQ(s.rt, 100);
        CHECK_EQ(s.hat, 3);
        uint32_t want = 1u << PADB_A | 1u << PADB_VIEW | 1u << PADB_MENU | 1u << PADB_SHARE | 1u << PADB_RIGHT |
                        1u << PADB_LT | 1u << PADB_SUP | 1u << PADB_SLEFT;
        CHECK_EQ(s.buttons, want);
    }
    /* X, Y, LB, RB, Xbox, LS, RS; centred hat; stick hysteresis: 12000 keeps a held direction, does not start one */
    mkreport(r, 0x8000 + 12000, 0x8000, 0, 0, 0, 0x0008 | 0x0010 | 0x0040 | 0x0080 | 0x1000 | 0x2000 | 0x4000, 0);
    pad_state_t s = { 0 };
    CHECK(padh_decode(&m, 1, r, 16, &s));
    padh_derive(&s, 1u << PADB_SRIGHT);
    CHECK_EQ(s.buttons, 1u << PADB_X | 1u << PADB_Y | 1u << PADB_LB | 1u << PADB_RB | 1u << PADB_XBOX | 1u << PADB_LS |
                        1u << PADB_RS | 1u << PADB_SRIGHT);
    padh_derive(&s, 0);
    CHECK_EQ(s.buttons & (1u << PADB_SRIGHT), 0);
    /* hat 8 = up-left; other report IDs: not ours */
    mkreport(r, 0x8000, 0x8000, 0, 0, 8, 0, 0);
    CHECK(padh_decode(&m, 1, r, 16, &s));
    padh_derive(&s, 0);
    CHECK_EQ(s.buttons, 1u << PADB_UP | 1u << PADB_LEFT);
    CHECK(!padh_decode(&m, 5, r, 16, &s));
}

TEST(btpad_keymap)
{
    padh_keymap_t k;
    padh_keymap_default(&k);
    int keys[16];
    CHECK_EQ(padh_keys_for(&k, 1u << PADB_XBOX, keys, 16), 0);          /* never the red key by default */
    unsigned n = padh_keys_for(&k, 1u << PADB_A | 1u << PADB_UP | 1u << PADB_SUP, keys, 16);
    CHECK_EQ(n, 2);
    CHECK_EQ(keys[0], EKEY_NAV_CENTER); CHECK_EQ(keys[1], EKEY_NAV_UP);
    CHECK_EQ(padh_keymap_apply(&k, "A=5, lt = SEND\n# comment\nY=#,XBOX=none"), 4);
    CHECK_EQ(k.key[PADB_A], EKEY_5); CHECK_EQ(k.key[PADB_LT], EKEY_SEND); CHECK_EQ(k.key[PADB_Y], EKEY_HASH);
    CHECK_EQ(k.key[PADB_XBOX], -1);
    CHECK_EQ(padh_keymap_apply(&k, "Q=OK"), -1);
    CHECK_EQ(padh_keymap_apply(&k, "A=NOSUCHKEY"), -1);
}

/* ---- the multiplexer against a scripted controller ---- */
static uint8_t sent[64][64];
static unsigned nsent, nacl;
static uint8_t acl_out[64][64];
static void t_cmd(const uint8_t *c, unsigned n) { if (nsent < 64) memcpy(sent[nsent++], c, n < 64 ? n : 64); }
static void t_acl(const uint8_t *a, unsigned n) { if (nacl < 64) memcpy(acl_out[nacl++], a, n < 64 ? n : 64); }
static const btpad_io_t tio = { t_cmd, t_acl };

static int keylog[32], nkeylog;
static int cap_filter(int code, int down) { if (nkeylog < 32) keylog[nkeylog++] = down ? code : -code; return 1; }

static int ev(const uint8_t *e, unsigned n)
{
    uint8_t b[260];
    memcpy(b, e, n);
    return btpad_on_event(b, &n);
}
static int cc(uint16_t op, uint8_t st)
{
    uint8_t e[6] = { 0x0E, 4, 1, (uint8_t)op, (uint8_t)(op >> 8), st };
    return ev(e, 6);
}
static int cs(uint16_t op, uint8_t st)
{
    uint8_t e[6] = { 0x0F, 4, st, 1, (uint8_t)op, (uint8_t)(op >> 8) };
    return ev(e, 6);
}
static uint16_t last_op(void) { return nsent ? (uint16_t)(sent[nsent - 1][0] | sent[nsent - 1][1] << 8) : 0; }

/* peer -> host ATT PDU on handle h */
static int att_from_pad(uint16_t h, const uint8_t *d, unsigned n)
{
    if (nacl) { uint8_t e[7] = { 0x13, 5, 1, (uint8_t)h, (uint8_t)(h >> 8), 1, 0 }; unsigned en = 7; btpad_on_event(e, &en); }
    uint8_t a[80] = { (uint8_t)h, (uint8_t)(0x20 | h >> 8), (uint8_t)(n + 4), 0, (uint8_t)n, 0, 4, 0 };
    memcpy(a + 8, d, n);
    return btpad_on_acl(a, n + 8);
}
static const uint8_t *last_att(void) { return nacl ? acl_out[nacl - 1] + 8 : NULL; }

static int xb[8], nxb;
static void xb_spy(int down) { if (nxb < 8) xb[nxb++] = down; }

TEST(btpad_mux)
{
    const char *p = write_conf();
    setenv("EL71_PAD_CONF", p, 1);
    setenv("EL71_PAD", "1", 1);
    setenv("EL71_PAD_RL", "0", 1);
    unsetenv("EL71_PAD_PAIR");
    CHECK_EQ(btpad_init(&tio), 1);
    unlink(p);
    btpad_test_reset();
    key_filter_fn saved = input_get_key_filter();
    input_set_key_filter(cap_filter);
    nsent = nacl = 0;
    nkeylog = 0;
    btpad_start();
    CHECK_EQ(last_op(), 0x0C01);                        /* Set Event Mask first, LE Meta bit on */
    CHECK_EQ(sent[0][10], 0x20);
    CHECK_EQ(cc(0x0C01, 0), 1);                         /* ours: absorbed */
    CHECK_EQ(last_op(), 0x0C6D);
    CHECK_EQ(cc(0x0C6D, 0), 1);
    CHECK_EQ(last_op(), 0x2002);
    { uint8_t e[9] = { 0x0E, 7, 1, 0x02, 0x20, 0, 64, 0, 4 }; CHECK_EQ(ev(e, 9), 1); }
    CHECK_EQ(last_op(), 0x1009);                        /* our identity (for SMP) */
    { uint8_t e[12] = { 0x0E, 10, 1, 0x09, 0x10, 0, 0x01, 0x00, 0x00, 0x00, 0x00, 0x02 }; CHECK_EQ(ev(e, 12), 1); }
    CHECK_EQ(last_op(), 0x200D);
    CHECK_EQ(sent[nsent - 1][3 + 12], 0);               /* own address: public (EL71's) */
    CHECK_EQ(cs(0x200D, 0), 1);
    /* EL71's own traffic passes; its Set Event Mask gets the LE bit; a guest Command Complete is not absorbed */
    uint8_t gm[11] = { 0x01, 0x0C, 8, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x1F, 0, 0 };
    btpad_on_guest_cmd(gm, 11);
    CHECK_EQ(gm[10], 0x20);
    CHECK_EQ(cc(0x0C24, 0), 0);
    uint8_t hfc[4] = { 0x31, 0x0C, 1, 1 };
    btpad_on_guest_cmd(hfc, 4);
    /* LE Connection Complete from the pad (handle 0x40) -> absorbed, encryption starts with the stored LTK */
    uint8_t lc[21] = { 0x3E, 19, 0x01, 0, 0x40, 0x00, 0, 0, 0x55, 0x44, 0x33, 0x22, 0x11, 0x02, 0x0C, 0, 0, 0, 0xC8, 0, 0 };
    CHECK_EQ(ev(lc, 21), 1);
    CHECK_EQ(btpad_test_handle(), 0x40);
    CHECK_EQ(last_op(), 0x2019);
    CHECK_EQ(sent[nsent - 1][15], 0xc8);                /* LTK as stored */
    CHECK_EQ(cs(0x2019, 0), 1);
    uint8_t ec[6] = { 0x08, 4, 0, 0x40, 0x00, 1 };
    CHECK_EQ(ev(ec, 6), 1);
    /* GATT discovery: Read By Group Type first */
    CHECK_EQ(nacl, 1);
    CHECK_EQ(last_att()[0], 0x10);
    { uint8_t r[] = { 0x11, 6, 0x01,0x00, 0x05,0x00, 0x00,0x18,  0x10,0x00, 0x14,0x00, 0x0F,0x18,  0x20,0x00, 0xFF,0xFF, 0x12,0x18 };
      CHECK_EQ(att_from_pad(0x40, r, sizeof r), 1); }
    /* a pad ATT request to our server meanwhile: MTU */
    { uint8_t r[3] = { 0x02, 0xB9, 0 }; att_from_pad(0x40, r, 3); CHECK_EQ(last_att()[0], 0x03); }
    /* host flow control: a credit per gamepad ACL packet */
    CHECK_EQ(last_op(), 0x0C35);
    /* the next request is Read By Type in the HID service; answer: Report Map 0x22, one Report 0x25 */
    nacl = 0;
    { uint8_t r[] = { 0x09, 7, 0x21,0x00, 0x02, 0x22,0x00, 0x4B,0x2A,  0x24,0x00, 0x12, 0x25,0x00, 0x4D,0x2A };
      att_from_pad(0x40, r, sizeof r); }
    CHECK_EQ(last_att()[0], 0x08);
    { uint8_t r[] = { 0x01, 0x08, 0x26, 0x00, 0x0A }; att_from_pad(0x40, r, sizeof r); }     /* end of HID chars */
    CHECK_EQ(last_att()[0], 0x08);                                                           /* battery service */
    { uint8_t r[] = { 0x09, 7, 0x11,0x00, 0x12, 0x12,0x00, 0x19,0x2A }; att_from_pad(0x40, r, sizeof r); }
    { uint8_t r[] = { 0x01, 0x08, 0x13, 0x00, 0x0A }; att_from_pad(0x40, r, sizeof r); }
    CHECK_EQ(last_att()[0], 0x04);                      /* Find Information: report 0x25: 0x26..0xFFFF */
    CHECK_EQ(last_att()[1], 0x26);
    { uint8_t r[] = { 0x05, 1, 0x26,0x00, 0x02,0x29, 0x27,0x00, 0x08,0x29 }; att_from_pad(0x40, r, sizeof r); }
    { uint8_t r[] = { 0x01, 0x04, 0x28, 0x00, 0x0A }; att_from_pad(0x40, r, sizeof r); }
    CHECK_EQ(last_att()[0], 0x04);                      /* battery level descriptors 0x13..0x14 */
    CHECK_EQ(last_att()[1], 0x13);
    { uint8_t r[] = { 0x05, 1, 0x13,0x00, 0x02,0x29 }; att_from_pad(0x40, r, sizeof r); }
    { uint8_t r[] = { 0x01, 0x04, 0x14, 0x00, 0x0A }; att_from_pad(0x40, r, sizeof r); }
    CHECK_EQ(last_att()[0], 0x0A);                      /* read Report Reference */
    CHECK_EQ(last_att()[1], 0x27);
    { uint8_t r[] = { 0x0B, 1, 1 }; att_from_pad(0x40, r, sizeof r); }
    CHECK_EQ(last_att()[0], 0x0A);                      /* Report Map read */
    CHECK_EQ(last_att()[1], 0x22);
    { uint8_t r[23] = { 0x0B }; memcpy(r + 1, xbox_map, 22); att_from_pad(0x40, r, 23); }
    unsigned off = 22;
    while (last_att()[0] == 0x0C) {                     /* Read Blob */
        CHECK_EQ(last_att()[3] | last_att()[4] << 8, off);
        uint8_t r[23] = { 0x0D };
        unsigned l = sizeof xbox_map - off > 22 ? 22 : sizeof xbox_map - off;
        memcpy(r + 1, xbox_map + off, l);
        off += l;
        att_from_pad(0x40, r, 1 + l);
        if (l < 22) break;
    }
    if (off % 22 == 0) { uint8_t r[5] = { 0x01, 0x0C, 0x22, 0, 0x07 }; att_from_pad(0x40, r, 5); }
    CHECK_EQ(off, sizeof xbox_map);
    CHECK_EQ(last_att()[0], 0x12);                      /* CCCD writes: report 0x26, battery 0x13 */
    CHECK_EQ(last_att()[1], 0x26);
    { uint8_t r[1] = { 0x13 }; att_from_pad(0x40, r, 1); }
    CHECK_EQ(last_att()[1], 0x13);
    { uint8_t r[1] = { 0x13 }; att_from_pad(0x40, r, 1); }
    CHECK_EQ(last_att()[0], 0x0A);                      /* battery read */
    { uint8_t r[2] = { 0x0B, 77 }; att_from_pad(0x40, r, 2); }
    btpad_snapshot_t s;
    btpad_snapshot(&s);
    CHECK_EQ(s.state, PAD_ST_READY);
    CHECK_EQ(s.battery, 77);
    /* notification: A + d-pad up */
    { uint8_t r[19] = { 0x1B, 0x25, 0x00 }; mkreport(r + 3, 0x8000, 0x8000, 0, 0, 1, 0x0001, 0); att_from_pad(0x40, r, 19); }
    input_poll();
    CHECK_EQ(nkeylog, 2);
    btpad_snapshot(&s);
    CHECK_EQ(s.seq, 1);
    CHECK_EQ(s.s.buttons, 1u << PADB_A | 1u << PADB_UP);
    /* rsvc keys off -> held keys released, no new keys */
    btpad_keys_enable(false);
    { uint8_t r[19] = { 0x1B, 0x25, 0x00 }; mkreport(r + 3, 0x8000, 0x8000, 0, 0, 0, 0x0002, 0); att_from_pad(0x40, r, 19); }
    input_poll();
    CHECK_EQ(nkeylog, 4);
    btpad_keys_enable(true);
    /* Xbox button -> EKEY_XBOX for the overlay (input_poll hands it to the Xbox hook, never the keypad), also while
     * an ELF has the pad's EL71 keys off; the overlay forcing the keys on (rsvc 0x701) brings them back */
    {
        xbox_hook_fn oldh = input_get_xbox_hook();
        input_set_xbox_hook(xb_spy);
        nxb = 0;
        btpad_keys_enable(false);
        int k0 = nkeylog;
        uint8_t r[19] = { 0x1B, 0x25, 0x00 };
        mkreport(r + 3, 0x8000, 0x8000, 0, 0, 0, 0x1000, 0); att_from_pad(0x40, r, 19);
        mkreport(r + 3, 0x8000, 0x8000, 0, 0, 0, 0x0000, 0); att_from_pad(0x40, r, 19);
        input_poll();
        CHECK_EQ(nxb, 2);
        CHECK_EQ(xb[0], 1);
        CHECK_EQ(xb[1], 0);
        CHECK_EQ(nkeylog, k0);                          /* no EL71 key */
        btpad_keys_force(true);
        mkreport(r + 3, 0x8000, 0x8000, 0, 0, 0, 0x0001, 0); att_from_pad(0x40, r, 19);
        input_poll();
        CHECK_EQ(nkeylog, k0 + 1);                      /* A = OK while the overlay is open */
        btpad_keys_force(false);                        /* keys off again: A released */
        input_poll();
        CHECK_EQ(nkeylog, k0 + 2);
        mkreport(r + 3, 0x8000, 0x8000, 0, 0, 0, 0x0000, 0); att_from_pad(0x40, r, 19);
        input_poll();
        input_set_xbox_hook(oldh);
        btpad_keys_enable(true);
    }
    /* NOCP: our handle removed, EL71's kept; only ours -> absorbed */
    { uint8_t e[11] = { 0x13, 9, 2, 0x40, 0x00, 1, 0, 0x0B, 0x00, 2, 0 };
      unsigned n = 11; CHECK_EQ(btpad_on_event(e, &n), 0); CHECK_EQ(n, 7); CHECK_EQ(e[2], 1); CHECK_EQ(e[3], 0x0B); CHECK_EQ(e[1], 5); }
    { uint8_t e[7] = { 0x13, 5, 1, 0x40, 0x00, 1, 0 }; CHECK_EQ(ev(e, 7), 1); }
    /* EL71's ACL on another handle passes; any LE meta event is hidden */
    { uint8_t a[9] = { 0x0B, 0x20, 5, 0, 1, 0, 0x40, 0, 0 }; CHECK_EQ(btpad_on_acl(a, 9), 0); }
    { uint8_t e[4] = { 0x3E, 2, 0x02, 0 }; CHECK_EQ(ev(e, 4), 1); }
    { uint8_t e[6] = { 0x05, 4, 0, 0x0B, 0x00, 0x13 }; CHECK_EQ(ev(e, 6), 0); }   /* EL71's disconnect */
    /* the pad leaves: keys up, reconnect; then a controller Reset (bridge) restarts the setup */
    nkeylog = 0;
    { uint8_t r[19] = { 0x1B, 0x25, 0x00 }; mkreport(r + 3, 0x8000, 0x8000, 0, 0, 0, 0x0001, 0); att_from_pad(0x40, r, 19); }
    { uint8_t e[6] = { 0x05, 4, 0, 0x40, 0x00, 0x13 }; CHECK_EQ(ev(e, 6), 1); }
    input_poll();
    CHECK_EQ(nkeylog, 2);
    CHECK_EQ(keylog[1], -EKEY_NAV_CENTER);
    CHECK_EQ(btpad_test_handle(), 0xFFFF);
    btpad_snapshot(&s);
    CHECK_EQ(s.state, PAD_ST_SEARCH);
    nsent = 0;
    CHECK_EQ(cc(0x0C03, 0), 0);                         /* Reset's Command Complete goes to its owner */
    CHECK_EQ(last_op(), 0x0C01);
    input_set_key_filter(saved);
    btpad_fini();
}

/* rsvc 0x600 through the entry (feature bit + STATE layout) */
TEST(btpad_rsvc_struct)
{
    CHECK_EQ(sizeof(rsvc_pad_t), 52);
    CHECK_EQ(RSVC_PAD_SRIGHT, 1u << PADB_SRIGHT);
    CHECK_EQ(RSVC_PAD_XBOX, 1u << PADB_XBOX);
}

TEST(btpad_activity)
{
    pad_state_t a, b;
    memset(&a, 0, sizeof a);
    b = a;
    CHECK(!padh_activity(&a, &b));                     /* idle pad (reports with jitter-free centre) */
    b.lx = 2000; CHECK(!padh_activity(&a, &b));        /* small stick noise */
    b.lx = 9000; CHECK(padh_activity(&a, &b));         /* stick held */
    b = a; b.buttons = 1; CHECK(padh_activity(&a, &b)); /* button held */
    a.buttons = 1; b.buttons = 0; CHECK(padh_activity(&a, &b));   /* released */
    a = b; b.rt = 500; CHECK(padh_activity(&a, &b));   /* trigger */
}
