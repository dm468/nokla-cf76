/* dev/btpad.c — BLE gamepad beside EL71's Bluetooth: HCI multiplexer, LE link, ATT/GATT (HOGP) client (btpad.h).
 *
 * The owner (dev/btuart.c, EL71_BT=smd) hands this module every controller event / ACL packet before EL71 sees it,
 * and every EL71 command before it goes out.  This module:
 *   - after each controller Reset (the runner's own at start, the bridge's when EL71 writes its BD address): Set
 *     Event Mask (default + LE Meta), LE Host Supported, LE Read Buffer Size, a resolvable private address made
 *     with KaiOS's local IRK (the gamepad bonded with KaiOS's identity, not with EL71's public address), then
 *     LE Create Connection to the bonded gamepad (stays pending in the controller until the pad advertises);
 *   - on the LE Connection Complete: LE Start Encryption with KaiOS's LTK (no SMP pairing), then GATT discovery of
 *     the HID service (Report Map, Report References, CCCDs) + Battery, then notifications -> reports;
 *   - hides the link from EL71: every LE Meta event, Command Complete / Status of its own commands (and of any LE
 *     opcode), events with its connection handle, its entries in Number Of Completed Packets, its ACL; answers the
 *     gamepad's ATT server requests / L2CAP signalling / SMP itself; returns controller-to-host flow-control credits
 *     for its ACL (EL71 enables Host Flow Control, 5 buffers) with Host Number Of Completed Packets;
 *   - EL71 commands are untouched, except Set Event Mask (the LE Meta bit is kept on).
 * Thread safety: one mutex; callers are btuart's reader thread (events, ACL, tick) and thread F (EL71 commands),
 * rsvc (snapshot) on thread F. */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>
#include <unistd.h>
#include <sys/stat.h>
#include "btpad.h"
#include "fb.h"
#include "input.h"
#include "log.h"

#define NOH 0xFFFFu

static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static const btpad_io_t *io;
static bool enabled, plog, stick_on = true;
static padh_keymap_t keymap;

/* ---------------------------------------------------------------- config (KaiOS bond) */
static struct {
    bool found;
    char name[64];
    uint8_t peer[6];           /* LSB first (HCI order) */
    uint8_t peer_type;
    uint8_t ltk[16], rnd[8];
    uint16_t ediv;
    uint8_t irk[16];           /* KaiOS local IRK, as stored (LSB first) */
    bool have_irk;
    uint8_t local[6];          /* KaiOS identity address (log only) */
    uint8_t pirk[16];          /* the pad's IRK (LE_KEY_PID, LSB first) */
    bool have_pirk;
    uint8_t bond_local[6];     /* own bond: the controller address it was made with */
} cfg;
static uint8_t ctl_addr[6];        /* controller public address (Read BD_ADDR after every reset), LSB first */
static bool ctl_addr_ok;

static int hexbytes(const char *s, uint8_t *o, unsigned max)
{
    unsigned n = 0;
    while (s[0] && s[1] && n < max) {
        unsigned v;
        if (sscanf(s, "%2x", &v) != 1) break;
        o[n++] = (uint8_t)v;
        s += 2;
    }
    return (int)n;
}

static int parse_bdaddr(const char *s, uint8_t *lsb)
{
    unsigned x[6];
    if (sscanf(s, "%x:%x:%x:%x:%x:%x", &x[0], &x[1], &x[2], &x[3], &x[4], &x[5]) != 6) return -1;
    for (int i = 0; i < 6; i++) lsb[5 - i] = (uint8_t)x[i];
    return 0;
}

int btpad_load_config(const char *path, const char *want, int any_hid)
{
    FILE *f = fopen(path, "r");
    memset(&cfg, 0, sizeof cfg);
    if (!f) return 0;
    char line[512], sect[64] = "";
    uint8_t want_a[6];
    bool want_ok = want && parse_bdaddr(want, want_a) == 0;
    struct { uint8_t a[6]; char name[64]; int type; uint8_t penc[28]; int npenc; bool hid; uint8_t pid[23]; int npid; } cur;
    memset(&cur, 0, sizeof cur);
    bool in_dev = false;
#define FLUSH_DEV() do { \
        if (in_dev && !cfg.found && cur.npenc >= 26 && \
            (want_ok ? !memcmp(cur.a, want_a, 6) : (strcasestr(cur.name, "xbox") != NULL || (any_hid && cur.hid)))) { \
            cfg.found = true; memcpy(cfg.peer, cur.a, 6); cfg.peer_type = (uint8_t)cur.type; \
            snprintf(cfg.name, sizeof cfg.name, "%s", cur.name); \
            memcpy(cfg.ltk, cur.penc, 16); memcpy(cfg.rnd, cur.penc + 16, 8); cfg.ediv = (uint16_t)(cur.penc[24] | cur.penc[25] << 8); \
            if (cur.npid >= 16) { memcpy(cfg.pirk, cur.pid, 16); cfg.have_pirk = true; } \
        } } while (0)
    while (fgets(line, sizeof line, f)) {
        char *s = line;
        while (*s == ' ' || *s == '\t') s++;
        s[strcspn(s, "\r\n")] = 0;
        if (*s == '[') {
            FLUSH_DEV();
            snprintf(sect, sizeof sect, "%.*s", (int)strcspn(s + 1, "]"), s + 1);
            memset(&cur, 0, sizeof cur);
            in_dev = parse_bdaddr(sect, cur.a) == 0;
            continue;
        }
        char *eq = strchr(s, '=');
        if (!eq) continue;
        char *k = s, *v = eq + 1, *e = eq;
        while (e > k && (e[-1] == ' ' || e[-1] == '\t')) e--;
        *e = 0;
        while (*v == ' ' || *v == '\t') v++;
        if (!strcmp(sect, "Adapter")) {
            if (!strcmp(k, "LE_LOCAL_KEY_IRK")) cfg.have_irk = hexbytes(v, cfg.irk, 16) == 16;
            else if (!strcmp(k, "Address")) parse_bdaddr(v, cfg.local);
        } else if (in_dev) {
            if (!strcmp(k, "Name")) snprintf(cur.name, sizeof cur.name, "%s", v);
            else if (!strcmp(k, "AddrType")) cur.type = atoi(v);
            else if (!strcmp(k, "LE_KEY_PENC")) cur.npenc = hexbytes(v, cur.penc, 28);
            else if (!strcmp(k, "LE_KEY_PID")) cur.npid = hexbytes(v, cur.pid, 23);
            else if (!strcmp(k, "Service") && strcasestr(v, "00001812-")) cur.hid = true;
        }
    }
    FLUSH_DEV();
#undef FLUSH_DEV
    fclose(f);
    /* the adapter section may come after the device: keep the IRK whatever the order */
    if (!cfg.found) return 0;
    return 1;
}

/* ---------------------------------------------------------------- AES-128 (FIPS-197) + RPA (Core Vol 3 Part H 2.2.2) */
static const uint8_t sbox[256] = {
    0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,
    0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
    0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,
    0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
    0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,
    0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
    0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,
    0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
    0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,
    0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
    0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16,
};

static uint8_t xt(uint8_t x) { return (uint8_t)((x << 1) ^ ((x >> 7) * 0x1b)); }

void btpad_aes128(const uint8_t key[16], const uint8_t in[16], uint8_t out[16])
{
    uint8_t rk[176], s[16];
    memcpy(rk, key, 16);
    uint8_t rcon = 1;
    for (int i = 16; i < 176; i += 4) {
        uint8_t t[4] = { rk[i - 4], rk[i - 3], rk[i - 2], rk[i - 1] };
        if (i % 16 == 0) {
            uint8_t u = t[0];
            t[0] = (uint8_t)(sbox[t[1]] ^ rcon); t[1] = sbox[t[2]]; t[2] = sbox[t[3]]; t[3] = sbox[u];
            rcon = xt(rcon);
        }
        for (int j = 0; j < 4; j++) rk[i + j] = rk[i - 16 + j] ^ t[j];
    }
    for (int i = 0; i < 16; i++) s[i] = in[i] ^ rk[i];
    for (int r = 1; r <= 10; r++) {
        uint8_t t[16];
        for (int i = 0; i < 16; i++) t[i] = sbox[s[(i + 4 * (i % 4)) % 16]];   /* SubBytes + ShiftRows */
        if (r < 10)
            for (int c = 0; c < 4; c++) {                                       /* MixColumns */
                uint8_t *p = t + 4 * c, a0 = p[0], a1 = p[1], a2 = p[2], a3 = p[3], x = a0 ^ a1 ^ a2 ^ a3;
                p[0] ^= x ^ xt(a0 ^ a1); p[1] ^= x ^ xt(a1 ^ a2); p[2] ^= x ^ xt(a2 ^ a3); p[3] ^= x ^ xt(a3 ^ a0);
            }
        for (int i = 0; i < 16; i++) s[i] = t[i] ^ rk[16 * r + i];
    }
    memcpy(out, s, 16);
}

/* ah(k, r) = e(k, 0^104 || r) mod 2^24; HCI-order (LSB first) key and address bytes */
void btpad_rpa(const uint8_t irk_lsb[16], const uint8_t prand[3], uint8_t a[6])
{
    uint8_t k[16], p[16] = { 0 }, o[16];
    for (int i = 0; i < 16; i++) k[i] = irk_lsb[15 - i];
    uint8_t r2 = (uint8_t)((prand[2] & 0x3F) | 0x40);
    p[13] = r2; p[14] = prand[1]; p[15] = prand[0];
    btpad_aes128(k, p, o);
    a[0] = o[15]; a[1] = o[14]; a[2] = o[13];
    a[3] = prand[0]; a[4] = prand[1]; a[5] = r2;
}

/* ---------------------------------------------------------------- link state */
enum { L_OFF, L_WAITRESET, L_SETUP, L_CONNECTING, L_ENC, L_GATT, L_READY, L_RETRY, L_IDLE, L_PAIRSCAN, L_PAIRCONN, L_PAIRING };
static const char *const lnames[] = { "off", "wait-reset", "setup", "connecting", "encrypting", "gatt", "ready", "retry",
                                      "idle (no bond)", "pair-scan", "pair-connect", "pairing" };
static int ls = L_OFF;
static uint16_t h = NOH;
static bool hfc;                         /* EL71 enabled controller-to-host flow control */
static unsigned le_bufs = 1, le_out, le_mtu = 27;
static uint64_t now_cached, retry_at, step_at, conn_at, enc_fail;
static unsigned nconn, nfail;
static uint32_t rng = 0x2780u;

/* our command queue: one of ours in flight at a time */
static uint8_t cq[16][48];
static unsigned cq_n;
static uint16_t inflight;
static uint64_t inflight_at;

/* ACL TX queue (no controller credit) */
static uint8_t aq[16][72];          /* ACL fragments (4-byte HCI header + <= 68 data) */
static unsigned aq_n;

/* RX reassembly */
static uint8_t rx[1024];
static unsigned rx_n, rx_need;

/* report / pad state */
static btpad_snapshot_t snap;
static uint32_t prev_btn;
static int held[16];
static unsigned nheld;
static bool keys_on = true;
static uint64_t keys_off_until;
static bool keys_forced;            /* the overlay is open (rsvc 0x701): EL71 keys on even if an ELF switched them off */
static bool xbox_armed;             /* the Xbox button was seen released on this link (its press that switched the pad
                                       on / reconnected it is not an overlay trigger) */
static uint64_t st_reports, st_keys, st_lat_ns, st_lat_max;

static uint64_t now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ull + (uint64_t)t.tv_nsec;
}

static uint32_t rnd32(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }

static void hexlog(const char *tag, const uint8_t *b, unsigned n)
{
    char s[3 * 32 + 8];
    unsigned k = 0;
    for (unsigned i = 0; i < n && i < 32; i++) k += (unsigned)snprintf(s + k, sizeof s - k, " %02x", b[i]);
    LOGI("pad", "%s %u:%s%s", tag, n, s, n > 32 ? " ..." : "");
}

static void set_state(int s)
{
    if (s == ls) return;
    LOGI("pad", "state %s -> %s", lnames[ls], lnames[s]);
    ls = s;
    snap.state = s == L_READY ? PAD_ST_READY : s == L_CONNECTING || s == L_RETRY || s == L_WAITRESET ? PAD_ST_SEARCH
               : s == L_OFF || s == L_IDLE ? PAD_ST_OFF : PAD_ST_SETUP;
}

/* ---------------------------------------------------------------- commands */
static void cmd_kick(void)
{
    if (inflight || !cq_n) return;
    uint8_t *c = cq[0];
    inflight = (uint16_t)(c[0] | c[1] << 8);
    inflight_at = now_cached;
    if (plog) hexlog("cmd", c, 3u + c[2]);
    io->cmd(c, 3u + c[2]);
    memmove(cq[0], cq[1], (cq_n - 1) * sizeof cq[0]);
    cq_n--;
}

static void cmd_q(uint16_t op, const void *p, unsigned n)
{
    if (cq_n >= 16 || n > 45) { LOGW("pad", "command queue full (%04x dropped)", op); return; }
    uint8_t *c = cq[cq_n++];
    c[0] = (uint8_t)op; c[1] = (uint8_t)(op >> 8); c[2] = (uint8_t)n;
    if (n) memcpy(c + 3, p, n);
    cmd_kick();
}

/* ---------------------------------------------------------------- keys */
static void keys_release(void)
{
    for (unsigned i = 0; i < nheld; i++) key_event(held[i], 0);
    nheld = 0;
}

static void keys_update(uint32_t buttons)
{
    int want[16];
    unsigned nw = keys_on || keys_forced ? padh_keys_for(&keymap, buttons, want, 16) : 0;
    for (unsigned i = 0; i < nheld;) {                   /* releases first */
        bool keep = false;
        for (unsigned j = 0; j < nw; j++) if (want[j] == held[i]) keep = true;
        if (!keep) { key_event(held[i], 0); held[i] = held[--nheld]; st_keys++; }
        else i++;
    }
    for (unsigned j = 0; j < nw; j++) {
        bool had = false;
        for (unsigned i = 0; i < nheld; i++) if (held[i] == want[j]) had = true;
        if (!had && nheld < 16) { held[nheld++] = want[j]; key_event(want[j], 1); st_keys++; }
    }
}

/* ---------------------------------------------------------------- link lifecycle */
static void link_down(const char *why)
{
    if (h != NOH || ls >= L_ENC) LOGI("pad", "gamepad link down (%s)", why);
    keys_release();
    h = NOH;
    le_out = 0;
    aq_n = 0;
    rx_n = rx_need = 0;
    prev_btn = 0;
    xbox_armed = false;
    memset(&snap.s, 0, sizeof snap.s);
}

static bool scanning;
static uint64_t nadv;

static void scan_set(bool on)
{
    uint8_t e[2] = { on, 0 };
    cmd_q(0x200C, e, 2);
    scanning = on;
}

/* reconnect: the pad in the controller's resolving list (its IRK; our side uses its public identity, local IRK 0)
 * and filter accept list -> background LE Create Connection that takes the pad's (directed) adverts from its
 * identity or an RPA (EL71_PAD_RL=0: plain Create Connection to the stored address) */
static bool use_rl, rl_off;

static void rl_setup(void)
{
    uint8_t z = 0;
    cmd_q(0x202D, &z, 1);                                   /* address resolution off while changing the lists */
    cmd_q(0x2029, NULL, 0);                                 /* clear resolving list */
    cmd_q(0x2010, NULL, 0);                                 /* clear filter accept list */
    uint8_t r[39] = { 0 };
    r[0] = cfg.peer_type & 1;
    memcpy(r + 1, cfg.peer, 6);
    memcpy(r + 7, cfg.pirk, 16);                            /* local IRK stays 0: we use our public address */
    cmd_q(0x2027, r, 39);                                   /* LE Add Device To Resolving List */
    uint8_t pm[8] = { (uint8_t)(cfg.peer_type & 1), cfg.peer[0], cfg.peer[1], cfg.peer[2], cfg.peer[3], cfg.peer[4], cfg.peer[5], 1 };
    cmd_q(0x204E, pm, 8);                                   /* LE Set Privacy Mode: device (the pad may advertise
                                                               from its identity address; network mode drops that) */
    uint8_t m[7] = { (uint8_t)(cfg.peer_type & 1), cfg.peer[0], cfg.peer[1], cfg.peer[2], cfg.peer[3], cfg.peer[4], cfg.peer[5] };
    cmd_q(0x2011, m, 7);                                    /* LE Add Device To Filter Accept List */
    uint8_t one = 1;
    cmd_q(0x202D, &one, 1);
}

static void create_conn(bool accept_list)
{
    uint8_t p[25] = {
        0x60, 0x00, 0x30, 0x00,                             /* scan interval 60 ms, window 30 ms */
        accept_list ? 0x01 : 0x00,
        (uint8_t)(cfg.peer_type & 1), cfg.peer[0], cfg.peer[1], cfg.peer[2], cfg.peer[3], cfg.peer[4], cfg.peer[5],
        0x00,                                               /* own address: public (the controller's = EL71's) */
        0x06, 0x00, 0x0C, 0x00,                             /* connection interval 7.5..15 ms */
        0x00, 0x00,                                         /* latency 0 */
        0xC8, 0x00,                                         /* supervision timeout 2 s */
        0x00, 0x00, 0x00, 0x00,
    };
    cmd_q(0x200D, p, 25);                                   /* LE Create Connection (pending until the pad shows up) */
}

static void connect_now(void)
{
    create_conn(use_rl);
    set_state(L_CONNECTING);
    conn_at = now_cached;
    LOGI("pad", "waiting for %s %02X:%02X:%02X:%02X:%02X:%02X (press its Xbox button)%s", cfg.name, cfg.peer[5],
         cfg.peer[4], cfg.peer[3], cfg.peer[2], cfg.peer[1], cfg.peer[0], use_rl ? "" : " [no resolving list]");
}

/* ---- pairing scan: an Xbox controller in pairing mode (fast blink) advertises undirected */
static uint64_t pair_until;
static unsigned pair_secs_start;                            /* EL71_PAD_PAIR: start pairing at the first setup */
static uint8_t cand[6], cand_t;
static bool cand_ok;
static char cand_name[40];

static void pair_scan_start(void)
{
    uint8_t sp[7] = { 0x01, 0x30, 0x00, 0x30, 0x00, 0x00, 0x00 };   /* active (names come in scan responses), 100 % */
    cmd_q(0x200B, sp, 7);
    scan_set(true);
    cand_ok = false;
    set_state(L_PAIRSCAN);
    LOGI("pad", "PAIRING: looking for a gamepad in pairing mode for %.0f s (Xbox: hold the pair button until the "
         "logo blinks fast)", (pair_until - now_cached) / 1e9);
}

static void begin(void)
{
    if (pair_until > now_cached) pair_scan_start();
    else if (cfg.found) connect_now();
    else set_state(L_IDLE);
}

static void setup_after_reset(void)
{
    link_down("controller reset");
    cq_n = 0;
    inflight = 0;
    scanning = false;
    hfc = false;
    le_out = 0;
    static const uint8_t mask[8] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x1F, 0x00, 0x20 };   /* default + LE Meta (61) */
    static const uint8_t lehost[2] = { 1, 0 };
    set_state(L_SETUP);
    if (pair_secs_start) { pair_until = now_cached + pair_secs_start * 1000000000ull; pair_secs_start = 0; }
    cmd_q(0x0C01, mask, 8);
    cmd_q(0x0C6D, lehost, 2);
    cmd_q(0x2002, NULL, 0);
    cmd_q(0x1009, NULL, 0);                                 /* our identity for SMP (= EL71's address) */
    use_rl = cfg.found && cfg.have_pirk && !rl_off;
    if (use_rl) rl_setup();
    begin();
}

/* ---------------------------------------------------------------- L2CAP out */
static void acl_send_raw(const uint8_t *a, unsigned n)
{
    if (plog) hexlog("acl>", a, n);
    io->acl(a, n);
    le_out++;
}

static void l2cap_send(uint16_t cid, const uint8_t *d, unsigned n)
{
    if (h == NOH || n > 120) return;
    uint8_t pdu[124];
    pdu[0] = (uint8_t)n; pdu[1] = 0; pdu[2] = (uint8_t)cid; pdu[3] = (uint8_t)(cid >> 8);
    memcpy(pdu + 4, d, n);
    unsigned tot = n + 4, frag = le_mtu < 68 ? le_mtu : 68;
    for (unsigned o = 0; o < tot; o += frag) {            /* fragments of the controller's LE data length */
        unsigned l = tot - o < frag ? tot - o : frag;
        uint8_t a[72];
        a[0] = (uint8_t)h; a[1] = (uint8_t)((h >> 8 & 0x0F) | (o ? 0x10 : 0x00));   /* PB 00 first, 01 continuation */
        a[2] = (uint8_t)l; a[3] = 0;
        memcpy(a + 4, pdu + o, l);
        if (le_out < le_bufs && !aq_n) acl_send_raw(a, l + 4);
        else if (aq_n < 16) memcpy(aq[aq_n++], a, l + 4);
        else { LOGW("pad", "ACL queue full"); return; }
    }
}

static void acl_flush(void)
{
    while (aq_n && le_out < le_bufs) {
        acl_send_raw(aq[0], 4u + aq[0][2]);
        memmove(aq[0], aq[1], (aq_n - 1) * sizeof aq[0]);
        aq_n--;
    }
}

/* ---------------------------------------------------------------- GATT client */
#define MAXCH 24
static struct {
    struct { uint16_t decl, vh, uuid, cccd, rref, end; uint8_t props, svc, rid, rtype; } ch[MAXCH];
    unsigned nch;
    uint16_t hid_s, hid_e, bat_s, bat_e;
    int step;                  /* G_* */
    unsigned idx;              /* current char / service */
    uint16_t next;             /* next start handle */
    uint8_t pending;           /* ATT request opcode in flight (0 none) */
    uint8_t map[1024];
    unsigned map_n;
    uint16_t map_vh, bat_vh;
    padh_map_t hm;
    bool hm_ok;
} g;
enum { G_SVC, G_CHR, G_DSC, G_RREF, G_MAP, G_CCCD, G_BAT, G_DONE };

static void att_req(const uint8_t *d, unsigned n)
{
    g.pending = d[0];
    step_at = now_cached;
    if (plog) hexlog("att>", d, n);
    l2cap_send(4, d, n);
}

static void att_find_type(uint8_t op, uint16_t s, uint16_t e, uint16_t uuid)
{
    uint8_t d[7] = { op, (uint8_t)s, (uint8_t)(s >> 8), (uint8_t)e, (uint8_t)(e >> 8), (uint8_t)uuid, (uint8_t)(uuid >> 8) };
    att_req(d, 7);
}

static void att_range(uint8_t op, uint16_t s, uint16_t e)
{
    uint8_t d[5] = { op, (uint8_t)s, (uint8_t)(s >> 8), (uint8_t)e, (uint8_t)(e >> 8) };
    att_req(d, 5);
}

static void att_read(uint16_t hd, int off)
{
    uint8_t d[5] = { off < 0 ? 0x0A : 0x0C, (uint8_t)hd, (uint8_t)(hd >> 8), (uint8_t)off, (uint8_t)(off >> 8) };
    att_req(d, off < 0 ? 3 : 5);
}

static void gatt_next(void);

static void gatt_start(void)
{
    memset(&g, 0, sizeof g);
    set_state(L_GATT);
    g.step = G_SVC;
    g.next = 1;
    gatt_next();
}

static bool ch_is_desc_wanted(unsigned i) { return g.ch[i].uuid == 0x2A4D || g.ch[i].uuid == 0x2A19; }

static void ready(void)
{
    g.step = G_DONE;
    g.hm_ok = g.map_n && padh_parse(g.map, g.map_n, &g.hm) > 0;
    unsigned nin = 0;
    for (unsigned i = 0; i < g.nch; i++) if (g.ch[i].uuid == 0x2A4D && g.ch[i].rtype == 1) nin++;
    LOGI("pad", "gamepad ready: %u input reports, Report Map %u bytes (%u fields%s), battery %d%%, setup %.0f ms after connect",
         nin, g.map_n, g.hm_ok ? g.hm.n : 0, g.hm_ok ? "" : ", fixed Xbox layout", snap.battery,
         (now_cached - conn_at) / 1e6);
    set_state(L_READY);
}

/* issue the next request of the discovery sequence */
static void gatt_next(void)
{
    for (;;) {
        switch (g.step) {
        case G_SVC:
            att_find_type(0x10, g.next, 0xFFFF, 0x2800);
            return;
        case G_CHR: {
            uint16_t s = g.idx == 0 ? g.hid_s : g.bat_s, e = g.idx == 0 ? g.hid_e : g.bat_e;
            if (g.idx > 1) { g.step = G_DSC; g.idx = 0; g.next = 0; continue; }
            if (!s || g.next > e) { g.idx++; g.next = g.idx == 1 ? g.bat_s : 0; continue; }
            if (g.next < s) g.next = s;
            att_find_type(0x08, g.next, e, 0x2803);
            return;
        }
        case G_DSC:
            while (g.idx < g.nch && !ch_is_desc_wanted(g.idx)) g.idx++;
            if (g.idx >= g.nch) { g.step = G_RREF; g.idx = 0; continue; }
            if (!g.next) g.next = (uint16_t)(g.ch[g.idx].vh + 1);
            if (g.next > g.ch[g.idx].end) { g.idx++; g.next = 0; continue; }
            att_range(0x04, g.next, g.ch[g.idx].end);
            return;
        case G_RREF:
            while (g.idx < g.nch && !(g.ch[g.idx].uuid == 0x2A4D && g.ch[g.idx].rref)) g.idx++;
            if (g.idx >= g.nch) { g.step = G_MAP; g.map_n = 0; continue; }
            att_read(g.ch[g.idx].rref, -1);
            return;
        case G_MAP:
            if (!g.map_vh) { g.step = G_CCCD; g.idx = 0; continue; }
            att_read(g.map_vh, g.map_n ? (int)g.map_n : -1);
            return;
        case G_CCCD:
            while (g.idx < g.nch && !(g.ch[g.idx].cccd && (g.ch[g.idx].props & 0x10) &&
                                      ((g.ch[g.idx].uuid == 0x2A4D && g.ch[g.idx].rtype == 1) || g.ch[g.idx].uuid == 0x2A19)))
                g.idx++;
            if (g.idx >= g.nch) { g.step = G_BAT; continue; }
            {
                uint16_t hd = g.ch[g.idx].cccd;
                uint8_t d[5] = { 0x12, (uint8_t)hd, (uint8_t)(hd >> 8), 0x01, 0x00 };
                att_req(d, 5);
            }
            return;
        case G_BAT:
            if (!g.bat_vh) { ready(); return; }
            att_read(g.bat_vh, -1);
            return;
        default:
            return;
        }
    }
}

static void gatt_rsp(const uint8_t *d, unsigned n)
{
    uint8_t op = d[0];
    bool err = op == 0x01;
    uint8_t ecode = err && n >= 5 ? d[4] : 0;
    g.pending = 0;
    switch (g.step) {
    case G_SVC:
        if (!err && op == 0x11 && n >= 2) {
            unsigned l = d[1];
            uint16_t last = 0xFFFF;
            for (unsigned o = 2; l >= 6 && o + l <= n; o += l) {
                uint16_t s = (uint16_t)(d[o] | d[o + 1] << 8), e = (uint16_t)(d[o + 2] | d[o + 3] << 8);
                uint16_t u = l == 6 ? (uint16_t)(d[o + 4] | d[o + 5] << 8) : 0;
                if (u == 0x1812 && !g.hid_s) { g.hid_s = s; g.hid_e = e; }
                if (u == 0x180F && !g.bat_s) { g.bat_s = s; g.bat_e = e; }
                last = e;
            }
            if (last != 0xFFFF && last >= g.next) { g.next = (uint16_t)(last + 1); break; }
        }
        if (!g.hid_s) {
            LOGW("pad", "no HID service on the gamepad (ATT error %02x)", ecode);
            set_state(L_RETRY);
            retry_at = now_cached + 5000000000ull;
            return;
        }
        LOGI("pad", "GATT: HID %04x-%04x, battery %04x-%04x", g.hid_s, g.hid_e, g.bat_s, g.bat_e);
        g.step = G_CHR; g.idx = 0; g.next = g.hid_s;
        break;
    case G_CHR: {
        uint16_t e = g.idx == 0 ? g.hid_e : g.bat_e;
        bool more = false;
        if (!err && op == 0x09 && n >= 2) {
            unsigned l = d[1];
            for (unsigned o = 2; l >= 7 && o + l <= n; o += l) {
                if (g.nch >= MAXCH) break;
                uint16_t decl = (uint16_t)(d[o] | d[o + 1] << 8);
                typeof(g.ch[0]) *c = &g.ch[g.nch++];
                memset(c, 0, sizeof *c);
                c->decl = decl;
                c->props = d[o + 2];
                c->vh = (uint16_t)(d[o + 3] | d[o + 4] << 8);
                c->uuid = l == 7 ? (uint16_t)(d[o + 5] | d[o + 6] << 8) : 0;
                c->svc = (uint8_t)g.idx;
                c->end = e;
                if (g.nch >= 2 && g.ch[g.nch - 2].svc == c->svc) g.ch[g.nch - 2].end = (uint16_t)(decl - 1);
                if (c->uuid == 0x2A4B && !g.map_vh) g.map_vh = c->vh;
                if (c->uuid == 0x2A19 && !g.bat_vh) g.bat_vh = c->vh;
                g.next = (uint16_t)(decl + 1);
                more = true;
            }
        }
        if (!more || g.next > e || g.next == 0) { g.idx++; g.next = g.idx == 1 ? g.bat_s : 0; }
        break;
    }
    case G_DSC: {
        bool more = false;
        if (!err && op == 0x05 && n >= 2 && d[1] == 1) {
            for (unsigned o = 2; o + 4 <= n; o += 4) {
                uint16_t hd = (uint16_t)(d[o] | d[o + 1] << 8), u = (uint16_t)(d[o + 2] | d[o + 3] << 8);
                if (u == 0x2902) g.ch[g.idx].cccd = hd;
                if (u == 0x2908) g.ch[g.idx].rref = hd;
                g.next = (uint16_t)(hd + 1);
                more = true;
            }
        } else if (!err && op == 0x05) {               /* 128-bit format: skip the rest of this range */
            more = false;
        }
        if (!more || g.next > g.ch[g.idx].end || g.next == 0) { g.idx++; g.next = 0; }
        break;
    }
    case G_RREF:
        if (!err && op == 0x0B && n >= 3) { g.ch[g.idx].rid = d[1]; g.ch[g.idx].rtype = d[2]; }
        g.idx++;
        break;
    case G_MAP:
        if (!err && (op == 0x0B || op == 0x0D)) {
            unsigned l = n - 1;
            if (g.map_n + l > sizeof g.map) l = sizeof g.map - g.map_n;
            memcpy(g.map + g.map_n, d + 1, l);
            g.map_n += l;
            if (n - 1 >= 22 && g.map_n < sizeof g.map) break;   /* full PDU: there may be more (Read Blob) */
        }
        g.step = G_CCCD; g.idx = 0;
        break;
    case G_CCCD:
        if (err) LOGW("pad", "CCCD write %04x: ATT error %02x", g.ch[g.idx].cccd, ecode);
        g.idx++;
        break;
    case G_BAT:
        if (!err && op == 0x0B && n >= 2) snap.battery = d[1];
        ready();
        return;
    default:
        return;
    }
    gatt_next();
}

/* ---------------------------------------------------------------- reports */
static int iabs(int v) { return v < 0 ? -v : v; }

bool padh_activity(const pad_state_t *p, const pad_state_t *c)
{
    if (c->buttons || c->buttons != p->buttons || c->hat) return true;
    if (iabs(c->lx) > 8000 || iabs(c->ly) > 8000 || iabs(c->rx) > 8000 || iabs(c->ry) > 8000) return true;
    if (iabs(c->lx - p->lx) > 4000 || iabs(c->ly - p->ly) > 4000 || iabs(c->rx - p->rx) > 4000 || iabs(c->ry - p->ry) > 4000)
        return true;
    return c->lt > 100 || c->rt > 100;
}

static void on_report(uint8_t rid, const uint8_t *d, unsigned n)
{
    uint64_t t0 = now_ns();
    pad_state_t s = snap.s;
    s.buttons = prev_btn;
    if (!padh_decode(g.hm_ok ? &g.hm : NULL, rid, d, n, &s)) {
        if (plog) hexlog("report?", d, n);
        return;
    }
    padh_derive(&s, prev_btn);
    if (!stick_on) s.buttons &= ~((1u << PADB_SUP) | (1u << PADB_SDOWN) | (1u << PADB_SLEFT) | (1u << PADB_SRIGHT));
    if (plog || (s.buttons & ~prev_btn & ((1u << PADB_LT) - 1)))
        LOGI("pad", "report %u: buttons %06x hat %u L %d,%d R %d,%d T %u,%u", rid, s.buttons, s.hat, s.lx, s.ly, s.rx, s.ry, s.lt, s.rt);
    if (keys_off_until && now_cached > keys_off_until) { keys_on = true; keys_off_until = 0; }
    if (s.buttons != prev_btn) keys_update(s.buttons);
    /* Xbox button -> overlay trigger (input.h EKEY_XBOX), independent of the EL71 key mapping and of KEYS 0 */
    bool xb = s.buttons & (1u << PADB_XBOX), was = prev_btn & (1u << PADB_XBOX);
    if (!xb) {
        if (was && xbox_armed) key_event(EKEY_XBOX, 0);
        xbox_armed = true;
    } else if (!was && xbox_armed) key_event(EKEY_XBOX, 1);
    if (padh_activity(&snap.s, &s)) fb_user_activity();    /* backlight on even with the pad's keys off */
    prev_btn = s.buttons;
    snap.s = s;
    snap.seq++;
    snap.last_ns = t0;
    st_reports++;
    uint64_t dt = now_ns() - t0;
    st_lat_ns += dt;
    if (dt > st_lat_max) st_lat_max = dt;
}

static void att_in(const uint8_t *d, unsigned n)
{
    if (!n) return;
    uint8_t op = d[0];
    if (plog && op != 0x1B) hexlog("att<", d, n);
    if (op == 0x1B || op == 0x1D) {                       /* notification / indication */
        if (n < 3) return;
        uint16_t hd = (uint16_t)(d[1] | d[2] << 8);
        if (op == 0x1D) { uint8_t c = 0x1E; l2cap_send(4, &c, 1); }
        if (hd == g.bat_vh && n >= 4) { snap.battery = d[3]; LOGI("pad", "battery %u%%", d[3]); return; }
        for (unsigned i = 0; i < g.nch; i++)
            if (g.ch[i].vh == hd && g.ch[i].uuid == 0x2A4D) { on_report(g.ch[i].rid, d + 3, n - 3); return; }
        if (plog) LOGI("pad", "notification for %04x ignored", hd);
        return;
    }
    if (op & 1 || op == 0x01) {                           /* response to our request */
        if (g.pending && ls == L_GATT) gatt_rsp(d, n);
        return;
    }
    if (op == 0x1E || (op & 0x40)) return;                /* confirmation, write command */
    /* request to our (empty) GATT server */
    if (op == 0x02) { uint8_t r[3] = { 0x03, 23, 0 }; l2cap_send(4, r, 3); return; }
    uint8_t r[5] = { 0x01, op, n >= 3 ? d[1] : 0, n >= 3 ? d[2] : 0,
                     (op == 0x04 || op == 0x06 || op == 0x08 || op == 0x10) ? 0x0A : (op == 0x0A || op == 0x0C || op == 0x12 || op == 0x16) ? 0x01 : 0x06 };
    l2cap_send(4, r, 5);
}

static void start_encryption(void)
{
    uint8_t p[28];
    p[0] = (uint8_t)h; p[1] = (uint8_t)(h >> 8);
    memcpy(p + 2, cfg.rnd, 8);
    p[10] = (uint8_t)cfg.ediv; p[11] = (uint8_t)(cfg.ediv >> 8);
    memcpy(p + 12, cfg.ltk, 16);
    cmd_q(0x2019, p, 28);
    set_state(L_ENC);
}

static void sig_in(const uint8_t *d, unsigned n)
{
    if (n < 4) return;
    uint8_t code = d[0], id = d[1];
    if (code == 0x12 && n >= 12) {                        /* Connection Parameter Update Request */
        uint8_t r[6] = { 0x13, id, 2, 0, 0, 0 };
        l2cap_send(5, r, 6);
        uint8_t p[14] = { (uint8_t)h, (uint8_t)(h >> 8), d[4], d[5], d[6], d[7], d[8], d[9], d[10], d[11], 0, 0, 0, 0 };
        LOGI("pad", "gamepad asks for interval %.2f-%.2f ms, latency %u, timeout %u ms", (d[4] | d[5] << 8) * 1.25,
             (d[6] | d[7] << 8) * 1.25, d[8] | d[9] << 8, (d[10] | d[11] << 8) * 10);
        cmd_q(0x2013, p, 14);
        return;
    }
    if (code & 1) return;                                 /* responses / reject */
    uint8_t r[6] = { 0x01, id, 2, 0, 0, 0 };              /* Command Reject: not understood */
    l2cap_send(5, r, 6);
}

/* ---------------------------------------------------------------- bond store (own pairing) */
static char bond_path[256], pair_file[256];
#define REQ_CANCEL 0xFFFFFFFFu
static volatile unsigned req_pair;          /* overlay: seconds, or REQ_CANCEL */
static volatile bool req_forget;

static void put_hex(FILE *f, const char *k, const uint8_t *b, unsigned n)
{
    fprintf(f, "%s=", k);
    for (unsigned i = 0; i < n; i++) fprintf(f, "%02x", b[i]);
    fprintf(f, "\n");
}

static void put_addr(FILE *f, const char *k, const uint8_t *a)
{
    fprintf(f, "%s=%02X:%02X:%02X:%02X:%02X:%02X\n", k, a[5], a[4], a[3], a[2], a[1], a[0]);
}

int btpad_bond_save(const char *path)
{
    if (!path || !*path) return -1;
    char tmp[300];
    snprintf(tmp, sizeof tmp, "%s.tmp", path);
    int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0600);
    if (fd < 0) return -1;
    FILE *f = fdopen(fd, "w");
    if (!f) { close(fd); return -1; }
    fprintf(f, "# el71-native gamepad bond (runner dev/btpad.c): LE Secure Connections, keys LSB first\n");
    fprintf(f, "name=%s\n", cfg.name);
    put_addr(f, "addr", cfg.peer);
    fprintf(f, "addr_type=%u\n", cfg.peer_type & 1);
    put_hex(f, "ltk", cfg.ltk, 16);
    if (cfg.have_pirk) put_hex(f, "irk", cfg.pirk, 16);
    put_addr(f, "local", cfg.bond_local);
    fflush(f);
    fsync(fd);
    fclose(f);
    if (rename(tmp, path)) { unlink(tmp); return -1; }
    chmod(path, 0600);
    return 0;
}

int btpad_bond_load(const char *path)
{
    FILE *f = path ? fopen(path, "r") : NULL;
    memset(&cfg, 0, sizeof cfg);
    if (!f) return 0;
    char line[256];
    bool a = false, k = false;
    while (fgets(line, sizeof line, f)) {
        line[strcspn(line, "\r\n")] = 0;
        char *v = strchr(line, '=');
        if (line[0] == '#' || !v) continue;
        *v++ = 0;
        if (!strcmp(line, "name")) snprintf(cfg.name, sizeof cfg.name, "%s", v);
        else if (!strcmp(line, "addr")) a = parse_bdaddr(v, cfg.peer) == 0;
        else if (!strcmp(line, "addr_type")) cfg.peer_type = (uint8_t)atoi(v);
        else if (!strcmp(line, "ltk")) k = hexbytes(v, cfg.ltk, 16) == 16;
        else if (!strcmp(line, "irk")) cfg.have_pirk = hexbytes(v, cfg.pirk, 16) == 16;
        else if (!strcmp(line, "local")) parse_bdaddr(v, cfg.bond_local);
    }
    fclose(f);
    cfg.found = a && k;
    if (!cfg.found) memset(&cfg, 0, sizeof cfg);
    return cfg.found;
}

/* ---------------------------------------------------------------- SMP: LE Secure Connections, Just Works, central */
enum { S_NONE, S_REQ, S_PK, S_CONF, S_RAND, S_CHECK, S_ENC, S_KEYS };
static struct {
    int st;
    uint8_t preq[7], pres[7];
    uint8_t sk[32], pk[64], ppk[64], dh[32];   /* MSB first */
    uint8_t na[16], nb[16], cb[16], mac[16], ltk[16];
    uint8_t a[7], b[7];                        /* initiator / responder address: type || address MSB first */
    uint8_t keys;                              /* responder key distribution still expected (bit 1 IdKey) */
    uint8_t pid_addr[6], pid_type;
    bool got_irk, got_id;
    uint64_t t;
} smp;
static int rnd_fd = -1;

static void rnd_bytes(uint8_t *b, unsigned n)
{
    if (rnd_fd >= 0 && read(rnd_fd, b, n) == (ssize_t)n) return;
    for (unsigned i = 0; i < n; i++) b[i] = (uint8_t)rnd32();      /* fallback (no /dev/urandom): weak */
}

static void rev(uint8_t *o, const uint8_t *i, unsigned n) { for (unsigned k = 0; k < n; k++) o[k] = i[n - 1 - k]; }

static void smp_send(const uint8_t *d, unsigned n)
{
    if (plog) hexlog("smp>", d, n);
    l2cap_send(6, d, n);
}

static void pair_fail(uint8_t reason, const char *why)
{
    LOGW("pad", "PAIRING failed: %s (reason %02x)", why, reason);
    if (smp.st && smp.st < S_ENC) { uint8_t f[2] = { 0x05, reason }; smp_send(f, 2); }
    smp.st = S_NONE;
    if (h != NOH) { uint8_t d[3] = { (uint8_t)h, (uint8_t)(h >> 8), 0x05 }; cmd_q(0x0406, d, 3); }
}

static void smp_start(const uint8_t *peer, uint8_t peer_type)
{
    memset(&smp, 0, sizeof smp);
    /* IO NoInputNoOutput, no OOB, AuthReq bonding + SC (no MITM), keys 16, we give none, we want the pad's IdKey */
    static const uint8_t req[7] = { 0x01, 0x03, 0x00, 0x09, 0x10, 0x00, 0x02 };
    memcpy(smp.preq, req, 7);
    smp.a[0] = 0;
    rev(smp.a + 1, ctl_addr, 6);
    smp.b[0] = peer_type & 1;
    rev(smp.b + 1, peer, 6);
    smp.st = S_REQ;
    smp.t = now_cached;
    set_state(L_PAIRING);
    LOGI("pad", "PAIRING: connected to %02X:%02X:%02X:%02X:%02X:%02X, starting LE Secure Connections", peer[5], peer[4],
         peer[3], peer[2], peer[1], peer[0]);
    smp_send(req, 7);
}

static void pair_done(void)
{
    smp.st = S_NONE;
    if (smp.got_id) { memcpy(cfg.peer, smp.pid_addr, 6); cfg.peer_type = smp.pid_type; }
    memcpy(cfg.bond_local, ctl_addr, 6);
    cfg.found = true;
    pair_until = 0;
    int r = btpad_bond_save(bond_path);
    LOGI("pad", "PAIRED with %s %02X:%02X:%02X:%02X:%02X:%02X (%s, IRK %s); bond %s %s", cfg.name, cfg.peer[5], cfg.peer[4],
         cfg.peer[3], cfg.peer[2], cfg.peer[1], cfg.peer[0], cfg.peer_type ? "random" : "public",
         cfg.have_pirk ? "yes" : "no", r ? "NOT saved to" : "saved in", bond_path[0] ? bond_path : "(no path)");
    gatt_start();
}

static void smp_in(const uint8_t *d, unsigned n)
{
    if (!n) return;
    if (plog) hexlog("smp<", d, n);
    uint8_t op = d[0];
    if (op == 0x0B) {                                     /* Security Request */
        if (!smp.st && ls != L_ENC) LOGI("pad", "gamepad asks for security (state %s)", lnames[ls]);
        return;
    }
    if (op == 0x05) {                                     /* Pairing Failed */
        LOGW("pad", "PAIRING: the pad refused (reason %02x%s)", n > 1 ? d[1] : 0,
             n > 1 && d[1] == 0x05 ? ": pairing not supported / not in pairing mode" : "");
        smp.st = S_NONE;
        if (h != NOH) { uint8_t c[3] = { (uint8_t)h, (uint8_t)(h >> 8), 0x05 }; cmd_q(0x0406, c, 3); }
        return;
    }
    if (op == 0x01) { uint8_t f[2] = { 0x05, 0x07 }; smp_send(f, 2); return; }   /* we are central: not supported */
    switch (smp.st) {
    case S_REQ:
        if (op != 0x02 || n < 7) break;
        memcpy(smp.pres, d, 7);
        if (!(d[3] & 0x08)) { pair_fail(0x05, "the pad offers only legacy pairing (not implemented)"); return; }
        smp.keys = d[6] & 0x02;
        do { rnd_bytes(smp.sk, 32); smp.sk[0] &= 0x7F; } while (!smp.sk[0] && !smp.sk[1]);
        if (!btpad_p256_pub(smp.sk, smp.pk)) { pair_fail(0x08, "P-256 key generation"); return; }
        {
            uint8_t m[65] = { 0x0C };
            rev(m + 1, smp.pk, 32);
            rev(m + 33, smp.pk + 32, 32);
            smp_send(m, 65);
        }
        smp.st = S_PK;
        return;
    case S_PK:
        if (op != 0x0C || n < 65) break;
        rev(smp.ppk, d + 1, 32);
        rev(smp.ppk + 32, d + 33, 32);
        if (!memcmp(smp.ppk, smp.pk, 32)) { pair_fail(0x0A, "the pad echoed our public key"); return; }
        if (!btpad_p256_dh(smp.sk, smp.ppk, smp.dh)) { pair_fail(0x0A, "the pad's public key is not on P-256"); return; }
        smp.st = S_CONF;
        return;
    case S_CONF:
        if (op != 0x03 || n < 17) break;
        rev(smp.cb, d + 1, 16);
        rnd_bytes(smp.na, 16);
        {
            uint8_t m[17] = { 0x04 };
            rev(m + 1, smp.na, 16);
            smp_send(m, 17);
        }
        smp.st = S_RAND;
        return;
    case S_RAND: {
        if (op != 0x04 || n < 17) break;
        rev(smp.nb, d + 1, 16);
        uint8_t c[16];
        btpad_f4(smp.ppk, smp.pk, smp.nb, 0, c);           /* Cb = f4(PKbx, PKax, Nb, 0) */
        if (memcmp(c, smp.cb, 16)) { pair_fail(0x04, "confirm value mismatch"); return; }
        btpad_f5(smp.dh, smp.na, smp.nb, smp.a, smp.b, smp.mac, smp.ltk);
        uint8_t io[3] = { smp.preq[3], smp.preq[2], smp.preq[1] }, r0[16] = { 0 }, ea[16];
        btpad_f6(smp.mac, smp.na, smp.nb, r0, io, smp.a, smp.b, ea);
        uint8_t m[17] = { 0x0D };
        rev(m + 1, ea, 16);
        smp_send(m, 17);
        smp.st = S_CHECK;
        return;
    }
    case S_CHECK: {
        if (op != 0x0D || n < 17) break;
        uint8_t eb[16], want[16], r0[16] = { 0 };
        uint8_t io[3] = { smp.pres[3], smp.pres[2], smp.pres[1] };
        rev(eb, d + 1, 16);
        btpad_f6(smp.mac, smp.nb, smp.na, r0, io, smp.b, smp.a, want);
        if (memcmp(eb, want, 16)) { pair_fail(0x0B, "DHKey check mismatch"); return; }
        rev(cfg.ltk, smp.ltk, 16);                          /* HCI order */
        memset(cfg.rnd, 0, 8);
        cfg.ediv = 0;
        smp.st = S_ENC;
        LOGI("pad", "PAIRING: keys agreed, encrypting (%.0f ms)", (now_cached - smp.t) / 1e6);
        start_encryption();
        return;
    }
    case S_ENC:                                           /* key PDUs may overtake the Encryption Change event */
    case S_KEYS:
        if (op == 0x08 && n >= 17) { memcpy(cfg.pirk, d + 1, 16); cfg.have_pirk = true; smp.got_irk = true; }
        else if (op == 0x09 && n >= 8) { smp.pid_type = d[1]; memcpy(smp.pid_addr, d + 2, 6); smp.got_id = true; }
        else break;
        if (smp.st == S_KEYS && smp.got_irk && smp.got_id) pair_done();
        return;
    default:
        return;
    }
    LOGW("pad", "PAIRING: unexpected SMP %02x in step %d", op, smp.st);
    pair_fail(0x08, "unexpected PDU");
}

static void l2cap_in(const uint8_t *p, unsigned n)
{
    if (n < 4) return;
    unsigned len = p[0] | p[1] << 8, cid = p[2] | p[3] << 8;
    if (len > n - 4) return;
    if (cid == 4) att_in(p + 4, len);
    else if (cid == 5) sig_in(p + 4, len);
    else if (cid == 6) smp_in(p + 4, len);
}

/* ---------------------------------------------------------------- events */
static void host_credit(void)
{
    if (!hfc || h == NOH) return;
    uint8_t c[8] = { 0x35, 0x0C, 5, 1, (uint8_t)h, (uint8_t)(h >> 8), 1, 0 };
    io->cmd(c, 8);                                        /* no Command Complete for this one */
}

static bool ad_match(const uint8_t *ad, unsigned dl, char *name, unsigned nmax)
{
    bool hid = false;
    name[0] = 0;
    for (unsigned q = 0; q + 1 < dl;) {
        unsigned l = ad[q];
        if (!l || q + 1 + l > dl) break;
        uint8_t t = ad[q + 1];
        if ((t == 0x09 || t == 0x08) && l - 1 < nmax) { memcpy(name, ad + q + 2, l - 1); name[l - 1] = 0; }
        if (t == 0x02 || t == 0x03)
            for (unsigned u = 2; u + 1 <= l; u += 2) if ((ad[q + u] | ad[q + u + 1] << 8) == 0x1812) hid = true;
        if (t == 0x19 && l >= 3 && (ad[q + 2] | ad[q + 3] << 8) >= 0x03C0 && (ad[q + 2] | ad[q + 3] << 8) <= 0x03C4) hid = true;
        q += 1 + l;
    }
    return hid || strcasestr(name, "xbox") || strcasestr(name, "controller") || strcasestr(name, "gamepad");
}

static void le_meta(const uint8_t *p, unsigned n)
{
    if (!n) return;
    uint8_t sub = p[0];
    if ((sub == 0x01 && n >= 19) || (sub == 0x0A && n >= 31)) {
        uint8_t st = p[1];
        uint16_t hd = (uint16_t)((p[2] | p[3] << 8) & 0x0FFF);
        uint8_t pt = p[5];
        const uint8_t *pa = p + 6;
        const uint8_t *tail = sub == 0x01 ? p + 12 : p + 24;
        if (st) {
            LOGI("pad", "LE connection attempt ended: status %02x", st);
            if (ls == L_CONNECTING || ls == L_PAIRCONN) { set_state(L_RETRY); retry_at = now_cached + 300000000ull; }
            return;
        }
        if (ls != L_PAIRCONN && !use_rl && memcmp(pa, cfg.peer, 6)) {
            LOGW("pad", "LE connection from an unexpected peer (handle %03x): disconnecting", hd);
            uint8_t d[3] = { (uint8_t)hd, (uint8_t)(hd >> 8), 0x13 };
            cmd_q(0x0406, d, 3);
            return;
        }
        h = hd;
        nconn++;
        conn_at = now_cached;
        LOGI("pad", "gamepad connected: handle %03x, peer %02X:%02X:%02X:%02X:%02X:%02X type %u, interval %.2f ms, latency %u, "
             "timeout %u ms", h, pa[5], pa[4], pa[3], pa[2], pa[1], pa[0], pt, (tail[0] | tail[1] << 8) * 1.25,
             tail[2] | tail[3] << 8, (tail[4] | tail[5] << 8) * 10);
        if (ls == L_PAIRCONN) smp_start(pa, pt);
        else start_encryption();
        return;
    }
    if (sub == 0x02 && n >= 2) {                          /* advertising reports: only while pairing */
        unsigned o = 2;
        for (unsigned i = 0; i < p[1] && o + 10 <= n; i++) {
            uint8_t et = p[o], at = p[o + 1];
            const uint8_t *a = p + o + 2;
            unsigned dl = p[o + 8];
            const uint8_t *ad = p + o + 9;
            if (o + 10 + dl > n) break;
            int8_t rssi = (int8_t)p[o + 9 + dl];
            nadv++;
            char name[40];
            bool m = ad_match(ad, dl, name, sizeof name);
            if (ls == L_PAIRSCAN) {
                bool is_cand = cand_ok && !memcmp(a, cand, 6) && at == cand_t;
                if (m && (plog || !is_cand))
                    LOGI("pad", "PAIRING: candidate %02X:%02X:%02X:%02X:%02X:%02X type %u evt %u rssi %d \"%s\"", a[5], a[4],
                         a[3], a[2], a[1], a[0], at, et, rssi, name);
                if (m) {
                    memcpy(cand, a, 6); cand_t = at; cand_ok = true;
                    if (name[0]) snprintf(cand_name, sizeof cand_name, "%s", name);
                    is_cand = true;
                }
                if (is_cand && et == 0x00) {                  /* connectable undirected: go */
                    scan_set(false);
                    memset(&cfg, 0, sizeof cfg);
                    memcpy(cfg.peer, a, 6);
                    cfg.peer_type = at;
                    snprintf(cfg.name, sizeof cfg.name, "%s", cand_name[0] ? cand_name : "gamepad");
                    use_rl = false;
                    create_conn(false);
                    set_state(L_PAIRCONN);
                    conn_at = now_cached;
                    return;
                }
            }
            o += 10 + dl;
        }
        return;
    }
    if (sub == 0x03 && n >= 10) {
        LOGI("pad", "connection update: status %02x interval %.2f ms latency %u timeout %u ms", p[1],
             (p[4] | p[5] << 8) * 1.25, p[6] | p[7] << 8, (p[8] | p[9] << 8) * 10);
        return;
    }
    if (sub == 0x05 && n >= 3) {                          /* LTK request (we are central: should not happen) */
        uint8_t d[2] = { p[1], p[2] };
        cmd_q(0x201B, d, 2);
    }
}

static void cmd_done(uint16_t op, const uint8_t *r, unsigned rn, bool status_evt)
{
    uint8_t st = rn ? r[0] : 0;
    if (st && op != 0x0C6D) LOGW("pad", "command %04x: status %02x", op, st);
    switch (op) {
    case 0x2002:
        if (!st && rn >= 4) {
            unsigned l = r[1] | r[2] << 8, nb = r[3];
            if (l && nb) { le_mtu = l; le_bufs = nb; }
            else { le_mtu = 27; le_bufs = 1; }              /* shared with BR/EDR: stay at one packet in flight */
            LOGI("pad", "LE buffers: %u x %u bytes%s", nb, l, l && nb ? "" : " (shared with ACL: using 1)");
        }
        break;
    case 0x200D:
        if (st) { set_state(L_RETRY); retry_at = now_cached + 2000000000ull; }
        break;
    case 0x1009:
        if (!st && rn >= 7) {
            memcpy(ctl_addr, r + 1, 6);
            ctl_addr_ok = true;
            if (cfg.found && memcmp(cfg.bond_local, ctl_addr, 6) && (cfg.bond_local[0] | cfg.bond_local[5]))
                LOGW("pad", "the bond was made with %02X:%02X:%02X:%02X:%02X:%02X but EL71 now uses %02X:%02X:%02X:%02X:%02X:%02X: "
                     "the pad will not reconnect -> pair again (el71.sh pad-pair)", cfg.bond_local[5], cfg.bond_local[4],
                     cfg.bond_local[3], cfg.bond_local[2], cfg.bond_local[1], cfg.bond_local[0], ctl_addr[5], ctl_addr[4],
                     ctl_addr[3], ctl_addr[2], ctl_addr[1], ctl_addr[0]);
        }
        break;
    case 0x2019:
        if (st) {
            LOGW("pad", "LE Start Encryption refused (%02x): disconnecting", st);
            uint8_t d[3] = { (uint8_t)h, (uint8_t)(h >> 8), 0x05 };
            cmd_q(0x0406, d, 3);
        }
        break;
    }
    (void)status_evt;
}

static int nocp(uint8_t *e, unsigned *n)
{
    if (*n < 3) return 0;
    unsigned cnt = e[2], o = 3, w = 3, kept = 0;
    for (unsigned i = 0; i < cnt && o + 4 <= *n; i++, o += 4) {
        uint16_t hd = (uint16_t)((e[o] | e[o + 1] << 8) & 0x0FFF);
        unsigned c = e[o + 2] | e[o + 3] << 8;
        if (h != NOH && hd == h) {
            le_out = c > le_out ? 0 : le_out - c;
            continue;
        }
        memmove(e + w, e + o, 4);
        w += 4;
        kept++;
    }
    if (kept == cnt) return 0;
    acl_flush();
    if (!kept) return 1;
    e[2] = (uint8_t)kept;
    e[1] = (uint8_t)(w - 2);
    *n = w;
    return 0;
}

int btpad_on_event(uint8_t *e, unsigned *n)
{
    if (!enabled || *n < 2) return 0;
    pthread_mutex_lock(&mu);
    now_cached = now_ns();
    int ours = 0;
    uint8_t code = e[0];
    const uint8_t *p = e + 2;
    unsigned pn = *n - 2;
    if (code == 0x0E && pn >= 3) {                         /* Command Complete */
        uint16_t op = (uint16_t)(p[1] | p[2] << 8);
        if (op == 0x0C03) {                               /* Reset (bridge / runner): everything starts over */
            if (ls != L_OFF) setup_after_reset();
        } else if (inflight && op == inflight) {
            inflight = 0;
            cmd_done(op, p + 3, pn - 3, false);
            ours = 1;
        } else if ((op >> 10) == 0x08) ours = 1;           /* stray LE opcode: EL71 never sends one */
        if (op == 0x0C31 && pn >= 4 && p[3] == 0) { /* EL71 Host Flow Control: tracked at the command */ }
    } else if (code == 0x0F && pn >= 4) {                  /* Command Status */
        uint16_t op = (uint16_t)(p[2] | p[3] << 8);
        if (inflight && op == inflight) {
            inflight = 0;
            cmd_done(op, p, 1, true);
            ours = 1;
        } else if ((op >> 10) == 0x08) ours = 1;
    } else if (code == 0x3E) {
        le_meta(p, pn);
        ours = 1;
    } else if (code == 0x13) {
        ours = nocp(e, n);
    } else if (h != NOH && (code == 0x05 || code == 0x08 || code == 0x30 || code == 0x0C) && pn >= 3 &&
               ((p[1] | p[2] << 8) & 0x0FFF) == h) {
        ours = 1;
        if (code == 0x05) {
            LOGI("pad", "gamepad disconnected: reason %02x%s", p[3], p[3] == 0x13 ? " (pad switched off / left)" :
                 p[3] == 0x08 ? " (supervision timeout: out of range or off)" : p[3] == 0x3D ? " (MIC failure)" : "");
            if (ls == L_ENC) nfail++;
            if (smp.st) LOGW("pad", "PAIRING interrupted (step %d)", smp.st);
            smp.st = S_NONE;
            link_down("disconnected");
            set_state(L_RETRY);
            retry_at = now_cached + 300000000ull;
        } else if (code == 0x08) {
            if (p[0] == 0 && pn >= 4 && p[3]) {
                LOGI("pad", "link encrypted (%.0f ms after connect)", (now_cached - conn_at) / 1e6);
                nfail = 0;
                if (smp.st == S_ENC) {
                    if (smp.keys && !(smp.got_irk && smp.got_id)) { smp.st = S_KEYS; set_state(L_PAIRING); }
                    else pair_done();
                } else gatt_start();
            } else {
                enc_fail++;
                LOGW("pad", "encryption failed: status %02x%s", p[0], p[0] == 0x06 ? " (PIN or key missing: the pad has "
                     "forgotten this bond -> pair again: el71.sh pad-pair)" : "");
                smp.st = S_NONE;
                uint8_t d[3] = { (uint8_t)h, (uint8_t)(h >> 8), 0x05 };
                cmd_q(0x0406, d, 3);
            }
        }
    } else if (h != NOH && code == 0x57 && pn >= 2 && ((p[0] | p[1] << 8) & 0x0FFF) == h) {
        ours = 1;
    }
    if (inflight && !ours && code != 0x0E && code != 0x0F) { /* nothing */ }
    cmd_kick();
    pthread_mutex_unlock(&mu);
    return ours;
}

int btpad_on_acl(const uint8_t *a, unsigned n)
{
    if (!enabled || n < 4) return 0;
    uint16_t hd = (uint16_t)((a[0] | a[1] << 8) & 0x0FFF);
    pthread_mutex_lock(&mu);
    if (h == NOH || hd != h) { pthread_mutex_unlock(&mu); return 0; }
    now_cached = now_ns();
    unsigned pb = a[1] >> 4 & 3, len = a[2] | a[3] << 8;
    const uint8_t *d = a + 4;
    if (len > n - 4) len = n - 4;
    if (pb == 2 || pb == 0) {                              /* start of an L2CAP PDU */
        rx_n = 0;
        rx_need = len >= 2 ? 4u + (d[0] | d[1] << 8) : 0;
    }
    if (rx_need && rx_n + len <= sizeof rx) { memcpy(rx + rx_n, d, len); rx_n += len; }
    else rx_need = 0;
    host_credit();
    if (rx_need && rx_n >= rx_need) {
        l2cap_in(rx, rx_n);
        rx_n = rx_need = 0;
    }
    cmd_kick();
    pthread_mutex_unlock(&mu);
    return 1;
}

void btpad_on_guest_cmd(uint8_t *c, unsigned n)
{
    if (!enabled || n < 3) return;
    uint16_t op = (uint16_t)(c[0] | c[1] << 8);
    pthread_mutex_lock(&mu);
    if (op == 0x0C01 && n >= 11) {
        if (!(c[10] & 0x20)) LOGI("pad", "EL71 Set Event Mask: LE Meta bit kept on");
        c[10] |= 0x20;
        c[3] |= 0x90;                                       /* Disconnection Complete (4), Encryption Change (7) */
    } else if (op == 0x0C31 && n >= 4) {
        hfc = c[3] & 1;
        LOGI("pad", "EL71 Host Flow Control %s", hfc ? "on: returning credits for the gamepad's ACL" : "off");
    } else if ((op >> 10) == 0x08) {
        LOGW("pad", "EL71 sent an LE command %04x (not expected)", op);
    }
    pthread_mutex_unlock(&mu);
}

void btpad_on_owner_cmd(const uint8_t *c, unsigned n) { (void)c; (void)n; }

void btpad_tick(uint64_t t)
{
    if (!enabled) return;
    pthread_mutex_lock(&mu);
    now_cached = t;
    if (inflight && t - inflight_at > 3000000000ull) {
        LOGW("pad", "command %04x: no answer in 3 s, going on", inflight);
        inflight = 0;
    }
    if (ls == L_RETRY && t >= retry_at) begin();
    /* pairing request from outside (el71.sh pad-pair): the file PAD_PAIR (seconds, default 60), polled every 2 s;
     * or from the overlay (btpad_pair_request / btpad_forget: flags set from another thread) */
    static uint64_t poll_at;
    unsigned req = 0;
    if (pair_file[0] && t >= poll_at) {
        poll_at = t + 2000000000ull;
        FILE *f = fopen(pair_file, "r");
        if (f) {
            unsigned secs = 0;
            if (fscanf(f, "%u", &secs) != 1 || secs < 10 || secs > 600) secs = 60;
            fclose(f);
            unlink(pair_file);
            LOGI("pad", "pairing requested (%s, %u s)", pair_file, secs);
            req = secs;
        }
    }
    if (req_forget) {
        req_forget = false;
        LOGI("pad", "forget the gamepad (overlay): %s%s deleted", bond_path[0] ? bond_path : "(no bond file)",
             cfg.found ? "" : " (none stored)");
        if (bond_path[0]) unlink(bond_path);
        memset(&cfg, 0, sizeof cfg);
        if (ls == L_PAIRSCAN) scan_set(false);
        pair_until = 0;
        if (ls == L_CONNECTING) { cmd_q(0x200E, NULL, 0); set_state(L_IDLE); }
        else if (h != NOH) { uint8_t d[3] = { (uint8_t)h, (uint8_t)(h >> 8), 0x13 }; cmd_q(0x0406, d, 3); }
        else if (ls == L_RETRY || ls == L_PAIRCONN) set_state(L_IDLE);
    }
    if (req_pair) {
        unsigned secs = req_pair;
        req_pair = 0;
        if (secs == REQ_CANCEL) {
            if (ls == L_PAIRSCAN) {
                LOGI("pad", "PAIRING: search stopped (overlay)");
                scan_set(false);
                pair_until = 0;
                if (btpad_bond_load(bond_path)) LOGI("pad", "back to the stored bond");
                set_state(L_RETRY);
                retry_at = t + 300000000ull;
            }
        } else {
            LOGI("pad", "pairing requested (overlay, %u s)", secs);
            req = secs;
        }
    }
    if (req) {
        pair_until = t + req * 1000000000ull;
        if (ls == L_PAIRSCAN) LOGI("pad", "PAIRING: already looking, now for %u s", req);
        else if (ls == L_CONNECTING) { cmd_q(0x200E, NULL, 0); set_state(L_RETRY); retry_at = t + 500000000ull; }
        else if (h != NOH) { uint8_t d[3] = { (uint8_t)h, (uint8_t)(h >> 8), 0x13 }; cmd_q(0x0406, d, 3); }
        else if (ls == L_IDLE || ls == L_RETRY) begin();
    }
    if (ls == L_PAIRSCAN && t >= pair_until) {
        LOGW("pad", "PAIRING: no gamepad in pairing mode found (%llu adverts seen)", (unsigned long long)nadv);
        scan_set(false);
        pair_until = 0;
        if (btpad_bond_load(bond_path)) LOGI("pad", "back to the stored bond");
        set_state(L_RETRY);
        retry_at = t + 300000000ull;
    }
    if ((ls == L_PAIRING || ls == L_PAIRCONN) && t - conn_at > 30000000000ull) {
        conn_at = t;
        if (h != NOH) pair_fail(0x08, "timeout (30 s)");
        else { cmd_q(0x200E, NULL, 0); set_state(L_RETRY); retry_at = t + 500000000ull; }
    }
    if (ls == L_GATT && g.pending && t - step_at > 10000000000ull) {
        LOGW("pad", "GATT step %d: no answer in 10 s, disconnecting", g.step);
        uint8_t d[3] = { (uint8_t)h, (uint8_t)(h >> 8), 0x13 };
        g.pending = 0;
        cmd_q(0x0406, d, 3);
    }
    if (keys_off_until && t > keys_off_until) { keys_on = true; keys_off_until = 0; }
    cmd_kick();
    pthread_mutex_unlock(&mu);
}

/* ---------------------------------------------------------------- init / API */
static void load_keymap(void)
{
    padh_keymap_default(&keymap);
    const char *e = getenv("EL71_PAD_STICK");
    stick_on = !(e && *e == '0');
    if (!stick_on) keymap.key[PADB_SUP] = keymap.key[PADB_SDOWN] = keymap.key[PADB_SLEFT] = keymap.key[PADB_SRIGHT] = -1;
    char path[512];
    const char *mf = getenv("EL71_PAD_MAPFILE"), *dir = getenv("EL71N_DIR");
    if (!mf && dir) { snprintf(path, sizeof path, "%s/pad.map", dir); mf = path; }
    if (mf) {
        FILE *f = fopen(mf, "r");
        if (f) {
            char buf[2048];
            size_t l = fread(buf, 1, sizeof buf - 1, f);
            buf[l] = 0;
            fclose(f);
            int r = padh_keymap_apply(&keymap, buf);
            LOGI("pad", "key map file %s: %d entries%s", mf, r, r < 0 ? " (syntax error: rest ignored)" : "");
        }
    }
    e = getenv("EL71_PAD_MAP");
    if (e && padh_keymap_apply(&keymap, e) < 0) LOGW("pad", "EL71_PAD_MAP: syntax error (use A=OK,B=RSOFT,...)");
}

int btpad_init(const btpad_io_t *o)
{
    io = o;
    enabled = false;
    const char *e = getenv("EL71_PAD");
    /* EL71_PAD=0: off.  Otherwise armed: the runner's own bond (pad.bond, made by el71.sh pad-pair / EL71_PAD_PAIR)
     * -> reconnects; no bond -> idle until a pairing is requested.  EL71_PAD_CONF=FILE: KaiOS bt_config instead
     * (experiment; such a bond did not reconnect, 2026-12-10) */
    if (e && (!strcmp(e, "0") || !strcmp(e, "off"))) return 0;
    const char *dir = getenv("EL71N_DIR"), *bp = getenv("EL71_PAD_BOND");
    if (bp) snprintf(bond_path, sizeof bond_path, "%s", bp);
    else if (dir) snprintf(bond_path, sizeof bond_path, "%s/pad.bond", dir);
    bp = getenv("EL71_PAD_PAIRFILE");
    if (bp) snprintf(pair_file, sizeof pair_file, "%s", bp);
    else if (dir) snprintf(pair_file, sizeof pair_file, "%s/PAD_PAIR", dir);
    const char *conf = getenv("EL71_PAD_CONF");
    if (conf) btpad_load_config(conf, getenv("EL71_PAD_ADDR"), 1);
    else btpad_bond_load(bond_path);
    e = getenv("EL71_PAD_PAIR");
    pair_secs_start = e ? (unsigned)atoi(e) : 0;
    e = getenv("EL71_PAD_RL");
    rl_off = e && *e == '0';
    e = getenv("EL71_PAD_LOG");
    plog = e && *e == '1';
    load_keymap();
    int fd = open("/dev/urandom", O_RDONLY | O_CLOEXEC);
    if (fd >= 0) { if (read(fd, &rng, sizeof rng) < 0) {} rnd_fd = fd; }
    if (!rng) rng = (uint32_t)now_ns() | 1;
    snap.battery = -1;
    enabled = true;
    ls = L_WAITRESET;
    snap.state = PAD_ST_SEARCH;
    if (cfg.found)
        LOGI("pad", "gamepad: %s %02X:%02X:%02X:%02X:%02X:%02X (%s%s), bond %s", cfg.name, cfg.peer[5], cfg.peer[4], cfg.peer[3],
             cfg.peer[2], cfg.peer[1], cfg.peer[0], cfg.peer_type & 1 ? "random" : "public", cfg.have_pirk ? ", IRK" : "",
             conf ? conf : bond_path);
    else
        LOGI("pad", "gamepad: no bond (%s)%s", bond_path[0] ? bond_path : "no EL71N_DIR",
             pair_secs_start ? ", pairing at start" : ": idle until el71.sh pad-pair");
    return 1;
}

bool btpad_enabled(void) { return enabled; }

int btpad_pair_request(unsigned secs)
{
    if (!enabled) return -1;
    if (secs && (secs < 10 || secs > 600)) secs = 60;
    req_pair = secs ? secs : REQ_CANCEL;
    return 0;
}

int btpad_forget(void)
{
    if (!enabled) return -1;
    req_forget = true;
    return 0;
}

void btpad_start(void)
{
    if (!enabled) return;
    pthread_mutex_lock(&mu);
    now_cached = now_ns();
    setup_after_reset();
    pthread_mutex_unlock(&mu);
}

void btpad_fini(void)
{
    if (!enabled) return;
    pthread_mutex_lock(&mu);
    keys_release();
    LOGI("pad", "stats: %u connections, %llu reports, %llu key events, decode %.1f us avg / %.1f us max, battery %d%%",
         nconn, (unsigned long long)st_reports, (unsigned long long)st_keys,
         st_reports ? st_lat_ns / 1e3 / st_reports : 0.0, st_lat_max / 1e3, snap.battery);
    enabled = false;
    pthread_mutex_unlock(&mu);
}

void btpad_snapshot(btpad_snapshot_t *o)
{
    pthread_mutex_lock(&mu);
    *o = snap;
    uint64_t t = now_ns();
    o->age_ms = snap.last_ns ? (uint32_t)((t - snap.last_ns) / 1000000u) : 0xFFFFFFFFu;
    if (keys_off_until && t > keys_off_until) { keys_on = true; keys_off_until = 0; }
    o->keys = keys_on;
    o->pair_left_s = (ls == L_PAIRSCAN || ls == L_PAIRCONN || ls == L_PAIRING) && pair_until > t
                   ? (unsigned)((pair_until - t + 999999999ull) / 1000000000ull) : ls == L_PAIRCONN || ls == L_PAIRING;
    o->bonded = cfg.found;
    if (!enabled) o->state = PAD_ST_OFF;
    pthread_mutex_unlock(&mu);
}

void btpad_keys_enable(bool on)
{
    pthread_mutex_lock(&mu);
    uint64_t t = now_ns();
    if (!on && keys_on) { keys_release(); LOGI("pad", "EL71 keys off: an ELF reads the gamepad"); }
    if (on && !keys_on) LOGI("pad", "EL71 keys on again");
    keys_on = on;
    keys_off_until = on ? 0 : t + 3000000000ull;            /* renewed by every STATE call while off */
    pthread_mutex_unlock(&mu);
}

void btpad_keys_force(bool on)
{
    pthread_mutex_lock(&mu);
    if (on != keys_forced) {
        LOGI("pad", "EL71 keys from the pad %s (overlay %s)", on ? "forced on" : "back to normal", on ? "open" : "closed");
        if (!on && !keys_on) keys_release();
        keys_forced = on;
    }
    pthread_mutex_unlock(&mu);
}

void btpad_keys_touch(void)
{
    pthread_mutex_lock(&mu);
    uint64_t t = now_ns();
    if (!keys_on) keys_off_until = t + 3000000000ull;
    pthread_mutex_unlock(&mu);
}

void btpad_test_reset(void)
{
    pthread_mutex_lock(&mu);
    keys_release();
    enabled = true;
    ls = L_WAITRESET;
    h = NOH;
    cq_n = 0; inflight = 0; aq_n = 0; le_out = 0; le_bufs = 1; le_mtu = 27; hfc = false;
    memset(&g, 0, sizeof g);
    memset(&snap, 0, sizeof snap);
    snap.battery = -1;
    prev_btn = 0;
    keys_on = true; keys_off_until = 0; keys_forced = false; xbox_armed = false;
    memset(&smp, 0, sizeof smp);
    pair_until = 0;
    padh_keymap_default(&keymap);
    pthread_mutex_unlock(&mu);
}

uint16_t btpad_test_handle(void) { return h; }
