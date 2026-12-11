/* tests/test_btpad_pair.c — gamepad pairing (btpad.h): LE Secure Connections crypto against the Core spec sample
 * data and RFC 4493, P-256 (debug key + an ECDH pair from python cryptography), and a whole scripted pairing:
 * pair scan -> connect -> SMP (the pad side computed with the same primitives) -> encryption -> keys -> bond file. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "test.h"
#include "btpad.h"

static void hx(uint8_t *o, const char *h) { for (unsigned i = 0; h[2 * i] && h[2 * i + 1]; i++) { unsigned v; sscanf(h + 2 * i, "%2x", &v); o[i] = (uint8_t)v; } }
static void rv(uint8_t *o, const uint8_t *i, unsigned n) { for (unsigned k = 0; k < n; k++) o[k] = i[n - 1 - k]; }

TEST(btpad_smp_crypto)
{
    uint8_t u[32], v[32], x[16], o[16], w[32], n2[16], a1[7], a2[7], mk[16], ltk[16], r[16], e[16];
    hx(u, "20b003d2f297be2c5e2c83a7e9f9a5b9eff49111acf4fddbcc0301480e359de6");
    hx(v, "55188b3d32f6bb9a900afcfbeed4e72a59cb9ac2f19d7cfb6b4fdd49f47fc5fd");
    hx(x, "d5cb8454d177733effffb2ec712baeab");
    btpad_f4(u, v, x, 0, o);
    hx(e, "f2c916f107a9bd1cf1eda1bea974872d");
    CHECK(!memcmp(o, e, 16));
    hx(w, "ec0234a357c8ad05341010a60a397d9b99796b13b4f866f1868d34f373bfa698");
    hx(n2, "a6e8e7cc25a75f6e216583f7ff3dc4cf");
    hx(a1, "0056123737bfce");
    hx(a2, "00a713702dcfc1");
    btpad_f5(w, x, n2, a1, a2, mk, ltk);
    hx(e, "2965f176a1084a02fd3f6a20ce636e20");
    CHECK(!memcmp(mk, e, 16));
    hx(e, "6986791169d7cd23980522b594750a38");
    CHECK(!memcmp(ltk, e, 16));
    hx(r, "12a3343bb453bb5408da42d20c2d0fc8");
    const uint8_t io[3] = { 0x01, 0x01, 0x02 };
    btpad_f6(mk, x, n2, r, io, a1, a2, o);
    hx(e, "e3c473989cd0e8c5d26c0b09da958f61");
    CHECK(!memcmp(o, e, 16));
    uint8_t k[16];                                      /* RFC 4493 example 1 (empty message) */
    hx(k, "2b7e151628aed2a6abf7158809cf4f3c");
    btpad_cmac(k, NULL, 0, o);
    hx(e, "bb1d6929e95937287fa37d129b756746");
    CHECK(!memcmp(o, e, 16));
    uint8_t sk[32], pk[64], sk2[32], pk2[64], dh[32], dh2[32], y[32];
    hx(sk, "3f49f6d4a3c55f3874c9b3e3d2103f504aff607beb40b7995899b8a6cd3c1abd");   /* SMP debug key */
    CHECK(btpad_p256_pub(sk, pk));
    CHECK(!memcmp(pk, u, 32));
    hx(y, "dc809c49652aeb6d63329abf5a52155c766345c28fed3024741c8ed01589d28b");
    CHECK(!memcmp(pk + 32, y, 32));
    hx(sk2, "1122334455667788990011223344556677889900aabbccddeeff001122334455");
    CHECK(btpad_p256_pub(sk2, pk2));
    hx(y, "9372bf5caef297853b108736a1f665a65acdb7526eb55ec0bb3aa1dfc63850c9");
    CHECK(!memcmp(pk2, y, 32));
    CHECK(btpad_p256_dh(sk, pk2, dh));
    CHECK(btpad_p256_dh(sk2, pk, dh2));
    hx(y, "a5d2621bbf685fee30f7d4114731ecbfeb0df2a652cb0fbeab690b7713738c0f");
    CHECK(!memcmp(dh, y, 32));
    CHECK(!memcmp(dh2, y, 32));
    pk2[63] ^= 1;                                       /* not on the curve */
    CHECK(!btpad_p256_dh(sk, pk2, dh));
}

/* ---- scripted controller + pad ---- */
static uint8_t sent[64][64], acl_out[64][100];
static unsigned nsent, nacl;
static void t_cmd(const uint8_t *c, unsigned n) { if (nsent < 64) memcpy(sent[nsent++], c, n < 64 ? n : 64); }
static void t_acl(const uint8_t *a, unsigned n) { if (nacl < 64) memcpy(acl_out[nacl++], a, n < 100 ? n : 100); }
static const btpad_io_t tio = { t_cmd, t_acl };
static uint16_t last_op(void) { return nsent ? (uint16_t)(sent[nsent - 1][0] | sent[nsent - 1][1] << 8) : 0; }
static int ev(const uint8_t *e, unsigned n) { uint8_t b[260]; memcpy(b, e, n); return btpad_on_event(b, &n); }
static int cc(uint16_t op, uint8_t st) { uint8_t e[6] = { 0x0E, 4, 1, (uint8_t)op, (uint8_t)(op >> 8), st }; return ev(e, 6); }
static int cs(uint16_t op, uint8_t st) { uint8_t e[6] = { 0x0F, 4, st, 1, (uint8_t)op, (uint8_t)(op >> 8) }; return ev(e, 6); }
static int l2_from_pad(uint16_t h, uint16_t cid, const uint8_t *d, unsigned n)
{
    if (nacl) { uint8_t e[7] = { 0x13, 5, 1, (uint8_t)h, (uint8_t)(h >> 8), 1, 0 }; ev(e, 7); }
    uint8_t a[100] = { (uint8_t)h, (uint8_t)(0x20 | h >> 8), (uint8_t)(n + 4), 0, (uint8_t)n, 0, (uint8_t)cid, 0 };
    memcpy(a + 8, d, n);
    return btpad_on_acl(a, n + 8);
}

/* the last L2CAP PDU sent (fragments joined), laid out like one ACL packet: [4 HCI][4 L2CAP][data] */
static const uint8_t *last_pdu(void)
{
    static uint8_t b[200];
    int i = (int)nacl - 1;
    while (i > 0 && (acl_out[i][1] & 0x30) == 0x10) i--;
    unsigned n = 0;
    for (int k = i; k < (int)nacl; k++) {
        unsigned l = acl_out[k][2];
        memcpy(b + 4 + n, acl_out[k] + 4, l);
        n += l;
    }
    memcpy(b, acl_out[i], 4);
    return b;
}

TEST(btpad_pairing)
{
    char bp[64];
    snprintf(bp, sizeof bp, "/tmp/btpad-test-%d.bond", (int)getpid());
    unlink(bp);
    setenv("EL71_PAD_BOND", bp, 1);
    setenv("EL71_PAD_PAIR", "30", 1);
    setenv("EL71_PAD_RL", "0", 1);
    setenv("EL71_PAD_PAIRFILE", "/nonexistent/PAD_PAIR", 1);
    unsetenv("EL71_PAD_CONF");
    unsetenv("EL71_PAD");
    CHECK_EQ(btpad_init(&tio), 1);
    unsetenv("EL71_PAD_PAIR");
    btpad_test_reset();
    nsent = nacl = 0;
    btpad_start();
    CHECK_EQ(cc(0x0C01, 0), 1); CHECK_EQ(cc(0x0C6D, 0), 1);
    { uint8_t e[9] = { 0x0E, 7, 1, 0x02, 0x20, 0, 64, 0, 4 }; ev(e, 9); }
    { uint8_t e[12] = { 0x0E, 10, 1, 0x09, 0x10, 0, 0x01, 0x00, 0x00, 0x00, 0x00, 0x02 }; ev(e, 12); }
    CHECK_EQ(last_op(), 0x200B);
    CHECK_EQ(sent[nsent - 1][3], 1);                    /* active scan */
    CHECK_EQ(cc(0x200B, 0), 1);
    CHECK_EQ(last_op(), 0x200C);
    CHECK_EQ(cc(0x200C, 0), 1);
    btpad_snapshot_t s;
    btpad_snapshot(&s);
    CHECK_EQ(s.state, PAD_ST_SETUP);
    static const uint8_t pad_a[6] = { 0x55, 0x44, 0x33, 0x22, 0x11, 0x02 };
    { uint8_t e[19] = { 0x3E, 17, 0x02, 1, 0x00, 0x00, 1, 2, 3, 4, 5, 6, 5, 4, 0x09, 'H', 'e', 'y', 0xC0 };
      CHECK_EQ(ev(e, 19), 1); CHECK_EQ(last_op(), 0x200C); }          /* not a pad: still scanning */
    {
        const char nm[] = "Xbox Wireless Controller";
        uint8_t e[64] = { 0x3E, 0, 0x02, 1, 0x00, 0x00 };
        memcpy(e + 6, pad_a, 6);
        unsigned dl = 3 + 2 + sizeof nm - 1;
        e[12] = (uint8_t)dl;
        uint8_t *ad = e + 13;
        ad[0] = 2; ad[1] = 0x01; ad[2] = 0x06;
        ad[3] = (uint8_t)sizeof nm; ad[4] = 0x09; memcpy(ad + 5, nm, sizeof nm - 1);
        e[13 + dl] = 0xC8;
        e[1] = (uint8_t)(12 + dl);
        CHECK_EQ(ev(e, 14 + dl), 1);
    }
    CHECK_EQ(last_op(), 0x200C);                        /* scan off */
    CHECK_EQ(sent[nsent - 1][3], 0);
    CHECK_EQ(cc(0x200C, 0), 1);
    CHECK_EQ(last_op(), 0x200D);
    CHECK(!memcmp(&sent[nsent - 1][3 + 6], pad_a, 6));
    CHECK_EQ(cs(0x200D, 0), 1);
    uint8_t lc[21] = { 0x3E, 19, 0x01, 0, 0x41, 0x00, 0, 0, 0x55, 0x44, 0x33, 0x22, 0x11, 0x02, 0x0C, 0, 0, 0, 0xC8, 0, 0 };
    CHECK_EQ(ev(lc, 21), 1);
    const uint8_t *q = last_pdu();
    CHECK_EQ(q[6], 6);                                  /* SMP */
    CHECK_EQ(q[8], 0x01);                               /* Pairing Request */
    uint8_t preq[7];
    memcpy(preq, q + 8, 7);
    CHECK_EQ(preq[3] & 0x08, 0x08);                     /* Secure Connections */
    uint8_t pres[7] = { 0x02, 0x03, 0x00, 0x09, 0x10, 0x00, 0x02 };
    l2_from_pad(0x41, 6, pres, 7);
    q = last_pdu();
    CHECK_EQ(q[8], 0x0C);
    uint8_t pka[64], skb[32], pkb[64], dhb[32];
    rv(pka, q + 9, 32); rv(pka + 32, q + 41, 32);
    hx(skb, "1122334455667788990011223344556677889900aabbccddeeff001122334455");
    btpad_p256_pub(skb, pkb);
    CHECK(btpad_p256_dh(skb, pka, dhb));
    { uint8_t m[65] = { 0x0C }; rv(m + 1, pkb, 32); rv(m + 33, pkb + 32, 32); l2_from_pad(0x41, 6, m, 65); }
    uint8_t nb[16], cb[16];
    memset(nb, 0x5A, 16);
    btpad_f4(pkb, pka, nb, 0, cb);
    { uint8_t m[17] = { 0x03 }; rv(m + 1, cb, 16); l2_from_pad(0x41, 6, m, 17); }
    q = last_pdu();
    CHECK_EQ(q[8], 0x04);                               /* Na */
    uint8_t na[16];
    rv(na, q + 9, 16);
    { uint8_t m[17] = { 0x04 }; rv(m + 1, nb, 16); l2_from_pad(0x41, 6, m, 17); }
    q = last_pdu();
    CHECK_EQ(q[8], 0x0D);                               /* Ea */
    uint8_t A[7] = { 0, 0x02, 0x00, 0x00, 0x00, 0x00, 0x01 }, B[7] = { 0, 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
    uint8_t mk[16], ltk[16], ea[16], ea_got[16], r0[16] = { 0 }, eb[16];
    btpad_f5(dhb, na, nb, A, B, mk, ltk);
    uint8_t ioa[3] = { preq[3], preq[2], preq[1] }, iob[3] = { pres[3], pres[2], pres[1] };
    btpad_f6(mk, na, nb, r0, ioa, A, B, ea);
    rv(ea_got, q + 9, 16);
    CHECK(!memcmp(ea, ea_got, 16));
    btpad_f6(mk, nb, na, r0, iob, B, A, eb);
    { uint8_t m[17] = { 0x0D }; rv(m + 1, eb, 16); l2_from_pad(0x41, 6, m, 17); }
    CHECK_EQ(last_op(), 0x2019);
    uint8_t ltk_hci[16];
    rv(ltk_hci, ltk, 16);
    CHECK(!memcmp(&sent[nsent - 1][3 + 12], ltk_hci, 16));
    CHECK_EQ(cs(0x2019, 0), 1);
    uint8_t irk[17] = { 0x08 };                         /* the pad's keys overtake the Encryption Change */
    memset(irk + 1, 0x77, 16);
    l2_from_pad(0x41, 6, irk, 17);
    uint8_t ida[8] = { 0x09, 0x00, 0x55, 0x44, 0x33, 0x22, 0x11, 0x02 };
    l2_from_pad(0x41, 6, ida, 8);
    uint8_t ec[6] = { 0x08, 4, 0, 0x41, 0x00, 1 };
    nacl = 0;
    CHECK_EQ(ev(ec, 6), 1);
    CHECK_EQ(nacl, 1);
    CHECK_EQ(acl_out[0][8], 0x10);                      /* GATT discovery started */
    btpad_fini();
    FILE *f = fopen(bp, "r");
    char buf[512] = "";
    if (f) { size_t l = fread(buf, 1, sizeof buf - 1, f); buf[l] = 0; fclose(f); }
    CHECK(strstr(buf, "addr=02:11:22:33:44:55") != NULL);
    CHECK(strstr(buf, "local=02:00:00:00:00:01") != NULL);
    CHECK(strstr(buf, "irk=77777777") != NULL);
    CHECK_EQ(btpad_bond_load(bp), 1);
    unlink(bp);
    CHECK_EQ(btpad_bond_load(bp), 0);
    unsetenv("EL71_PAD_BOND");
    unsetenv("EL71_PAD_PAIRFILE");
    unsetenv("EL71_PAD_RL");
}

/* the overlay's "Pair gamepad" item (rsvc 0x70C): pairing search on request, stop, forget the stored pad */
static uint64_t mono(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint64_t)t.tv_sec * 1000000000ull + (uint64_t)t.tv_nsec; }
TEST(btpad_overlay_pair_forget)
{
    char bp[64];
    snprintf(bp, sizeof bp, "/tmp/btpad-test-ovl-%d.bond", (int)getpid());
    FILE *f = fopen(bp, "w");
    if (f) { fprintf(f, "name=Xbox Wireless Controller\naddr=02:11:22:33:44:55\ntype=0\nltk=00112233445566778899aabbccddeeff\n"); fclose(f); }
    setenv("EL71_PAD_BOND", bp, 1);
    setenv("EL71_PAD_RL", "0", 1);
    setenv("EL71_PAD_PAIRFILE", "/nonexistent/PAD_PAIR", 1);
    unsetenv("EL71_PAD_CONF"); unsetenv("EL71_PAD"); unsetenv("EL71_PAD_PAIR");
    CHECK_EQ(btpad_init(&tio), 1);
    btpad_test_reset();
    btpad_snapshot_t s;
    btpad_snapshot(&s);
    int bonded0 = s.bonded;
    nsent = nacl = 0;
    btpad_start();
    CHECK_EQ(cc(0x0C01, 0), 1); CHECK_EQ(cc(0x0C6D, 0), 1);
    { uint8_t e[9] = { 0x0E, 7, 1, 0x02, 0x20, 0, 64, 0, 4 }; ev(e, 9); }
    { uint8_t e[12] = { 0x0E, 10, 1, 0x09, 0x10, 0, 0x01, 0x00, 0x00, 0x00, 0x00, 0x02 }; ev(e, 12); }
    if (last_op() == 0x200D) CHECK_EQ(cs(0x200D, 0), 1);   /* the stored pad: LE Create Connection pending */
    CHECK_EQ(btpad_pair_request(30), 0);
    btpad_tick(mono());
    if (last_op() == 0x200E) { CHECK_EQ(cc(0x200E, 0), 1); btpad_tick(mono() + 600000000ull); }
    CHECK_EQ(last_op(), 0x200B);                         /* pairing scan parameters */
    CHECK_EQ(cc(0x200B, 0), 1);
    CHECK_EQ(last_op(), 0x200C);
    CHECK_EQ(sent[nsent - 1][3], 1);
    CHECK_EQ(cc(0x200C, 0), 1);
    btpad_snapshot(&s);
    CHECK(s.pair_left_s >= 25 && s.pair_left_s <= 31);
    CHECK_EQ(btpad_pair_request(0), 0);                   /* stop looking */
    btpad_tick(mono());
    CHECK_EQ(last_op(), 0x200C);
    CHECK_EQ(sent[nsent - 1][3], 0);
    CHECK_EQ(cc(0x200C, 0), 1);
    btpad_snapshot(&s);
    CHECK_EQ(s.pair_left_s, 0);
    CHECK_EQ(btpad_forget(), 0);                          /* forget: bond file gone, nothing stored */
    btpad_tick(mono());
    btpad_snapshot(&s);
    CHECK_EQ(s.bonded, 0);
    CHECK(access(bp, F_OK) != 0);
    (void)bonded0;
    btpad_fini();
    unlink(bp);
    unsetenv("EL71_PAD_BOND"); unsetenv("EL71_PAD_PAIRFILE"); unsetenv("EL71_PAD_RL");
}

/* rsvc 0x600 through the runner services entry */
#include "rsvc.h"
#define REQ 0xA8C00000u
static int32_t rcall(uint32_t op, uint32_t a1)
{
    cpu_regs_t r;
    memset(&r, 0, sizeof r);
    r.r[0] = op; r.r[1] = a1;
    rsvc_call(&r);
    return (int32_t)r.r[0];
}

TEST(btpad_rsvc_state)
{
    rsvc_pad_t *v = (rsvc_pad_t *)(uintptr_t)REQ;
    btpad_fini();                                       /* off: no feature bit, -ENOSYS */
    CHECK_EQ(rcall(RSVC_PAD_STATE, REQ), -RSVC_ENOSYS);
    setenv("EL71_PAD_BOND", "/nonexistent/pad.bond", 1);
    setenv("EL71_PAD_PAIRFILE", "/nonexistent/PAD_PAIR", 1);
    unsetenv("EL71_PAD_CONF"); unsetenv("EL71_PAD"); unsetenv("EL71_PAD_PAIR");
    CHECK_EQ(btpad_init(&tio), 1);
    btpad_test_reset();
    rsvc_info_t *inf = (rsvc_info_t *)(uintptr_t)REQ;
    memset(inf, 0, sizeof *inf);
    inf->size = sizeof *inf;
    rcall(RSVC_PROBE, REQ);
    CHECK(inf->features & RSVC_F_PAD);
    memset(v, 0x55, sizeof *v + 8);
    v->size = sizeof *v;
    CHECK(rcall(RSVC_PAD_STATE, REQ) >= 0);
    CHECK_EQ(v->size, sizeof *v);
    CHECK_EQ(v->seq, 0);
    CHECK_EQ(v->battery, -1);
    CHECK_EQ(v->keys, 1);
    CHECK_EQ(v->age_ms, 0xFFFFFFFFu);
    CHECK_EQ(*(uint32_t *)(uintptr_t)(REQ + sizeof *v), 0x55555555u);
    CHECK_EQ(rcall(RSVC_PAD_KEYS, 0), 0);
    rcall(RSVC_PAD_STATE, REQ);
    CHECK_EQ(v->keys, 0);
    CHECK_EQ(rcall(RSVC_PAD_KEYS, 1), 0);
    rcall(RSVC_PAD_STATE, REQ);
    CHECK_EQ(v->keys, 1);
    CHECK_EQ(rcall(RSVC_PAD_STATE, 0x10), -RSVC_EFAULT);
    btpad_fini();
    unsetenv("EL71_PAD_BOND"); unsetenv("EL71_PAD_PAIRFILE");
}
