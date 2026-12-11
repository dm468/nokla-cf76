/* dev/btuart.c — Bluetooth for EL71: USART1 (F1800000, VIC 26-33, BT chip PMB8761, H4 + HCILL) modelled with real
 * FIFOs/IRQs/DMA requests, and the H4 byte stream bridged to a host HCI controller (task BT, 2026-12-06).
 *
 * Guest side: the firmware's PMB8761 driver ("BtDD", A0527xxx) talks H4 over USART1 (TX/RX by DMA + IRQ, HCILL
 * sleep bytes 0x30-0x33).  This model parses the TX byte stream into HCI packets and hands them to a backend; the
 * backend's events/ACL come back as H4 bytes in the RX buffer (unbounded host side, the 8-byte FIFO is virtual).
 * Translation (the EL71 initialises a PMB8761, the host controller is something else):
 *   - vendor commands (OGF 0x3F: PMB8761 patches, baud rate, sleep mode...) are not forwarded; they get a local
 *     Command Complete (status 0) so the driver proceeds;  HCILL WAKE_UP_IND 0x32 -> WAKE_UP_ACK 0x33 locally.
 *   - everything else (Reset, inquiry, connections, ACL) goes to the controller unchanged.
 * Backends (env EL71_BT): unset/"off" = no chip (as before: commands vanish, the firmware reports a BT error),
 *   "smd" = Nokia 2780 Pronto/WCNSS through /dev/smd3 (commands/events) + /dev/smd2 (ACL), raw HCI without the H4
 *   indicator (root; KaiOS's BT HAL must not run; at exit the controller is reset so KaiOS re-initialises it),
 *   "fake" = local fake controller (Command Complete with plausible values, empty inquiry) for PC tests.
 * EL71_BT_LOG=1 logs every HCI packet (hex, first 32 bytes) at INFO; default logs commands + events only (not ACL).
 * EL71_BT_ADDR=xx:xx:xx:xx:xx:xx (smd): BD address written to Pronto (NVM tag 2) before the firmware starts;
 *   default 00:01:E3:71:xx:yy derived from the Nokia's own address (so KaiOS pairings do not clash).
 * Threads: backend reader thread -> locked queue; thread F drains it from a 1 ms timer (only while a backend is
 * open) into the RX buffer and raises RX/TMO IRQs or DMA requests. */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "btpad.h"
#include "dev.h"
#include "decode.h"
#include "irq.h"
#include "lcd.h"
#include "log.h"
#include "pmb_mod.h"
#include "sysregs.h"
#include "timers.h"

#define RXBUF 65536
#define FIFO 8
#define USART1_DMA_REQ_TX 6    /* DMAC request lines (TX 6 seen in trace; RX assumed 7) */
#define USART1_DMA_REQ_RX 7

static const int lines[8] = { 26, 27, 28, 29, 30, 31, 32, 33 };

static struct {
    pmod_clc_t clc;
    pmod_srb_t srb;
    uint32_t pisel, con, bg, fdv, pmw, txb, abcon, abstat, rxfcon, txfcon, fccon, dmae, tmo;
    uint8_t rx[RXBUF];
    unsigned rx_r, rx_n;
    htimer_t *tick, *cts_t;
    bool cts;                     /* chip CTS (active = ready); rises 5 ms after the baud generator starts */
    uint64_t rx_bytes, tx_bytes, nacc;
    unsigned trace;               /* first N register accesses logged */
    /* H4 parser (guest TX) */
    uint8_t pk[1100];
    unsigned pk_n, pk_need;
} u;

static int backend;               /* 0 off, 1 smd, 2 fake */
static int bt_log;
static int fd_cmd = -1, fd_acl = -1;
static pthread_t rd_thread;
static volatile int rd_stop;
static int wake_fd[2] = { -1, -1 };
static pthread_mutex_t q_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t wr_mu = PTHREAD_MUTEX_INITIALIZER;   /* smd writes: thread F (EL71) + reader (gamepad) */
static uint8_t q[RXBUF];
static unsigned q_n;
static uint64_t st_cmd, st_evt, st_acl_tx, st_acl_rx, st_vendor;
static uint8_t bd_addr[6];        /* LSB first */
static int addr_forced;           /* EL71_BT_ADDR given: the firmware's own address (EEPROM) is replaced by it */
static uint16_t swallow[16];      /* opcodes whose Command Complete from the controller is dropped (bridge's own) */
static unsigned nswallow;
static uint8_t replay[8][40];     /* standard commands sent before the firmware's BD address (re-sent after Reset) */
static unsigned nreplay;
static int have_addr;
static uint64_t fake_inq_end;

/* ------------------------------------------------------------------ logging */
static void hexlog(const char *tag, const uint8_t *b, unsigned n)
{
    char s[3 * 40 + 8];
    unsigned k = 0;
    for (unsigned i = 0; i < n && i < 40; i++) k += (unsigned)snprintf(s + k, sizeof s - k, " %02x", b[i]);
    LOGI("bt", "%s %u:%s%s", tag, n, s, n > 40 ? " ..." : "");
}

static ssize_t smd_write(int fd, const void *b, size_t n)
{
    pthread_mutex_lock(&wr_mu);
    ssize_t r = write(fd, b, n);
    pthread_mutex_unlock(&wr_mu);
    return r;
}

/* gamepad (dev/btpad.c) transport: its own commands / ACL into the same controller */
static void pad_cmd(const uint8_t *c, unsigned n)
{
    if (fd_cmd >= 0 && smd_write(fd_cmd, c, n) != (ssize_t)n) LOGW("bt", "smd3 write (pad): %s", strerror(errno));
}
static void pad_acl(const uint8_t *a, unsigned n)
{
    if (fd_acl >= 0 && smd_write(fd_acl, a, n) != (ssize_t)n) LOGW("bt", "smd2 write (pad): %s", strerror(errno));
}
static const btpad_io_t pad_io = { pad_cmd, pad_acl };

/* ------------------------------------------------------------------ host -> guest queue */
bool pm_lean_ticks(void);
static void q_put(const uint8_t *b, unsigned n)
{
    pthread_mutex_lock(&q_mu);
    if (q_n + n <= sizeof q) { memcpy(q + q_n, b, n); q_n += n; }
    else LOGW("bt", "rx queue full, %u bytes dropped", n);
    pthread_mutex_unlock(&q_mu);
    if (u.tick && pm_lean_ticks()) htimer_post(u.tick);   /* power: F drains it now (the tick runs at 1 ms only while data moves) */
}

/* power: 1 ms drain while anything is queued or waits in the FIFO, else a 100 ms safety tick (q_put posts the
 * tick from the reader thread, so idle BT costs 10 wake-ups/s instead of 1000) */
#define BT_TICK_FAST_NS 1000000ull
#define BT_TICK_IDLE_NS 100000000ull
bool pm_lean_ticks(void);
static uint64_t tick_period;
static void tick_rate(bool busy)
{
    uint64_t p = busy || !pm_lean_ticks() ? BT_TICK_FAST_NS : BT_TICK_IDLE_NS;   /* GSM on: as before */
    if (p != tick_period) { tick_period = p; htimer_periodic(u.tick, p); }
}

/* link state for the Nokia outer-display status screen (sublcd.c): ACL handles from Connection Complete /
 * Disconnection Complete events, chip "on" from the BTSB script start (FF36) while the USART baud generator runs */
static uint16_t acl_h[8];
static volatile int acl_n, chip_up;
int bt_links(void) { return acl_n > 0; }   /* power (dev/pm.c): a Bluetooth link is up */

static void track_links(const uint8_t *e, unsigned n)
{
    if (e[0] == 0x03 && n >= 13 && e[2] == 0 && e[11] == 1) {          /* Connection Complete, ACL */
        uint16_t h = (uint16_t)((e[3] | e[4] << 8) & 0x0FFF);
        if (acl_n < 8) acl_h[acl_n++] = h;
    } else if (e[0] == 0x05 && n >= 6 && e[2] == 0) {                  /* Disconnection Complete */
        uint16_t h = (uint16_t)((e[3] | e[4] << 8) & 0x0FFF);
        for (int i = 0; i < acl_n; i++) if (acl_h[i] == h) { acl_h[i] = acl_h[--acl_n]; break; }
    }
}

int btuart_link_state(void)      /* 0 off, 1 on, 2 ACL link up; any thread (racy read is fine) */
{
    if (!backend || !chip_up || !(u.con & USART_CON_CON_R)) return 0;
    return acl_n > 0 ? 2 : 1;
}

static void evt_to_guest(const uint8_t *e, unsigned n)   /* e = event code, len, params (no indicator) */
{
    uint8_t b[260];
    if (n > 258) return;
    track_links(e, n);
    b[0] = 0x04;
    memcpy(b + 1, e, n);
    st_evt++;
    if (bt_log || e[0] != 0x13) hexlog("evt", e, n);   /* skip Number Of Completed Packets unless verbose */
    q_put(b, n + 1);
}

static void cmd_complete(uint16_t op, const uint8_t *ret, unsigned rn)
{
    uint8_t e[260] = { 0x0E, (uint8_t)(3 + rn), 1, (uint8_t)op, (uint8_t)(op >> 8) };
    memcpy(e + 5, ret, rn);
    evt_to_guest(e, 5 + rn);
}

/* ------------------------------------------------------------------ fake controller (PC tests) */
static void fake_cmd(const uint8_t *c, unsigned n)
{
    uint16_t op = c[0] | c[1] << 8;
    uint8_t r[80] = { 0 };
    unsigned rn = 1;
    switch (op) {
    case 0x1009: memcpy(r + 1, "\x56\x34\x12\x71\xE3\x00", 6); rn = 7; break;           /* Read BD_ADDR */
    case 0x1001: memcpy(r + 1, "\x03\x00\x00\x03\x1D\x00\x00\x00", 8); rn = 9; break;   /* Local Version (1.2) */
    case 0x1005: memcpy(r + 1, "\xFD\x03\x40\x08\x00\x08\x00", 7); rn = 8; break;       /* Buffer Size */
    case 0x1003: memcpy(r + 1, "\xFF\xFF\x8F\xFE\x9B\xF9\x00\x80", 8); rn = 9; break;   /* Features */
    case 0x1002: memset(r + 1, 0xFF, 64); rn = 65; break;                                 /* Supported cmds */
    case 0x0401: {                                                                         /* Inquiry */
        uint8_t e[6] = { 0x0F, 4, 0, 1, 0x01, 0x04 };
        evt_to_guest(e, 6);
        fake_inq_end = host_now_ns() + 3000000000ull;
        return;
    }
    default: break;
    }
    cmd_complete(op, r, rn);
}

/* ------------------------------------------------------------------ Pronto (SMD) backend */
static void evt_from_ctrl(const uint8_t *b, unsigned n);
static void *rd_main(void *arg)
{
    uint8_t b[2048 + 1];
    while (!rd_stop) {
        struct pollfd pf[3] = { { fd_cmd, POLLIN, 0 }, { fd_acl, POLLIN, 0 }, { wake_fd[0], POLLIN, 0 } };
        int r = poll(pf, 3, btpad_enabled() ? 100 : 500);
        btpad_tick(host_now_ns());
        if (r <= 0) continue;
        if (pf[0].revents & POLLIN) {
            int n = (int)read(fd_cmd, b, sizeof b - 1);
            /* one read may hold several events: split by the length byte */
            for (int o = 0; n > 0 && o + 2 <= n;) {
                int len = 2 + b[o + 1];
                if (o + len > n) { LOGW("bt", "smd3: truncated event (%d of %d)", n - o, len); break; }
                evt_from_ctrl(b + o, (unsigned)len);
                o += len;
            }
        }
        if (pf[1].revents & POLLIN) {
            int n = (int)read(fd_acl, b, sizeof b - 1);
            for (int o = 0; n > 0 && o + 4 <= n;) {
                int len = 4 + (b[o + 2] | b[o + 3] << 8);
                if (o + len > n) { LOGW("bt", "smd2: truncated ACL (%d of %d)", n - o, len); break; }
                uint8_t a[1100];
                if (len + 1 > (int)sizeof a) { LOGW("bt", "smd2: ACL too long %d", len); break; }
                if (btpad_on_acl(b + o, (unsigned)len)) { o += len; continue; }   /* the gamepad's link */
                a[0] = 0x02;
                memcpy(a + 1, b + o, (size_t)len);
                st_acl_rx++;
                if (bt_log) hexlog("acl<", a + 1, (unsigned)len);
                q_put(a, (unsigned)len + 1);
                o += len;
            }
        }
        if (pf[2].revents & POLLIN) { char c[16]; if (read(wake_fd[0], c, sizeof c) < 0) {} }
    }
    return NULL;
}

static void evt_from_ctrl(const uint8_t *b0, unsigned n)
{
    int drop = 0;
    uint8_t b[260];
    if (n > sizeof b) return;
    memcpy(b, b0, n);
    if (btpad_on_event(b, &n)) {                          /* the gamepad's own (dev/btpad.c): EL71 never sees it */
        if (bt_log) hexlog("evt(pad)", b, n);
        return;
    }
    if (n >= 6 && (b[0] == 0x0E || b[0] == 0x0F)) {
        uint16_t op = b[0] == 0x0E ? (uint16_t)(b[3] | b[4] << 8) : (uint16_t)(b[4] | b[5] << 8);
        pthread_mutex_lock(&q_mu);
        for (unsigned i = 0; i < nswallow; i++)
            if (swallow[i] == op) { swallow[i] = swallow[--nswallow]; drop = 1; break; }
        pthread_mutex_unlock(&q_mu);
        if (drop) hexlog("evt(bridge)", b, n);
    }
    if (!drop) evt_to_guest(b, n);
}

/* synchronous command during setup (before the reader thread runs): returns the Command Complete length */
static int smd_cmd_sync(uint16_t op, const uint8_t *p, unsigned n, uint8_t *ev, unsigned evmax)
{
    uint8_t c[260] = { (uint8_t)op, (uint8_t)(op >> 8), (uint8_t)n };
    memcpy(c + 3, p, n);
    if (write(fd_cmd, c, n + 3) != (ssize_t)(n + 3)) return -1;
    for (int t = 0; t < 20; t++) {
        struct pollfd pf = { fd_cmd, POLLIN, 0 };
        if (poll(&pf, 1, 100) <= 0) continue;
        int r = (int)read(fd_cmd, ev, evmax);
        if (r >= 6 && ev[0] == 0x0E && (ev[3] | ev[4] << 8) == op) return r;
    }
    return -1;
}

static int parse_addr(const char *s, uint8_t *a)
{
    unsigned x[6];
    if (sscanf(s, "%x:%x:%x:%x:%x:%x", &x[0], &x[1], &x[2], &x[3], &x[4], &x[5]) != 6) return -1;
    for (int i = 0; i < 6; i++) a[5 - i] = (uint8_t)x[i];
    return 0;
}

static int smd_open(void)
{
    fd_cmd = open("/dev/smd3", O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    fd_acl = open("/dev/smd2", O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_cmd < 0 || fd_acl < 0) {
        LOGE("bt", "open /dev/smd3,/dev/smd2: %s (root? KaiOS BT HAL running?)", strerror(errno));
        if (fd_cmd >= 0) close(fd_cmd);
        if (fd_acl >= 0) close(fd_acl);
        fd_cmd = fd_acl = -1;
        return -1;
    }
    uint8_t ev[300];
    for (int i = 0; i < 5; i++) { struct pollfd pf = { fd_cmd, POLLIN, 0 }; if (poll(&pf, 1, 50) > 0) { if (read(fd_cmd, ev, sizeof ev) < 0) {} } }
    /* BD address: NVM tag 2 (Pronto keeps it across HCI Reset) */
    const char *as = getenv("EL71_BT_ADDR");
    if (as && parse_addr(as, bd_addr) == 0) have_addr = addr_forced = 1;
    if (!have_addr) {
        /* derive from the Nokia's address property (ro.boot.btmacaddr, passed by el71.sh as EL71_BT_NOKIA) */
        const char *nk = getenv("EL71_BT_NOKIA");
        unsigned lo = 0x7101;
        if (nk && strlen(nk) >= 12) lo = (unsigned)strtoul(nk + 8, NULL, 16) & 0xFFFF;
        uint8_t a[6] = { (uint8_t)lo, (uint8_t)(lo >> 8), 0x71, 0xE3, 0x01, 0x00 };
        memcpy(bd_addr, a, 6);
        have_addr = 1;
    }
    uint8_t tag[9] = { 0x01, 0x02, 0x06 };
    memcpy(tag + 3, bd_addr, 6);
    int r = smd_cmd_sync(0xFC0B, tag, 9, ev, sizeof ev);
    LOGI("bt", "pronto NVM tag 2 (BD addr %02X:%02X:%02X:%02X:%02X:%02X): %s", bd_addr[5], bd_addr[4], bd_addr[3],
         bd_addr[2], bd_addr[1], bd_addr[0], r > 0 ? "ok" : "no reply");
    r = smd_cmd_sync(0x0C03, NULL, 0, ev, sizeof ev);
    LOGI("bt", "pronto reset: %s", r > 0 && ev[5] == 0 ? "ok" : "failed");
    r = smd_cmd_sync(0x1009, NULL, 0, ev, sizeof ev);
    if (r >= 12) LOGI("bt", "pronto BD addr now %02X:%02X:%02X:%02X:%02X:%02X", ev[11], ev[10], ev[9], ev[8], ev[7], ev[6]);
    if (pipe2(wake_fd, O_NONBLOCK | O_CLOEXEC) < 0) return -1;
    if (pthread_create(&rd_thread, NULL, rd_main, NULL)) return -1;
    return 0;
}

static void smd_close(void)
{
    if (fd_cmd < 0) return;
    rd_stop = 1;
    if (write(wake_fd[1], "x", 1) < 0) {}
    pthread_join(rd_thread, NULL);
    uint8_t ev[300];
    int r = smd_cmd_sync(0x0C03, NULL, 0, ev, sizeof ev);      /* leave the controller idle (no scans/links) */
    LOGI("bt", "pronto reset at exit: %s", r > 0 ? "ok" : "no reply");
    close(fd_cmd); close(fd_acl);
    fd_cmd = fd_acl = -1;
}

/* ------------------------------------------------------------------ guest TX: H4 packets */
static void tx_packet(const uint8_t *p, unsigned n)
{
    if (p[0] == 0x01) {                                  /* command */
        uint16_t op = p[1] | p[2] << 8;
        if (backend == 1) btpad_on_guest_cmd((uint8_t *)p + 1, n - 1);   /* Set Event Mask keeps LE Meta on */
        st_cmd++;
        hexlog("cmd", p + 1, n - 1);
        if (op == 0xFC06 && n == 10 && backend == 1) {   /* PMB8761 "write BD address" (MSB first) -> Pronto */
            uint8_t c[16] = { 0x0B, 0xFC, 9, 0x01, 0x02, 0x06 };
            for (int i = 0; i < 6; i++) {
                if (!addr_forced) bd_addr[i] = p[4 + 5 - i];
                c[6 + i] = bd_addr[i];
            }
            if (addr_forced) LOGI("bt", "firmware BD addr %02X:%02X:%02X:%02X:%02X:%02X replaced by EL71_BT_ADDR", p[4], p[5],
                                  p[6], p[7], p[8], p[9]);
            static const uint8_t rst[3] = { 0x03, 0x0C, 0 };
            pthread_mutex_lock(&q_mu);
            swallow[nswallow++] = 0xFC0B;
            swallow[nswallow++] = 0x0C03;
            for (unsigned i = 0; i < nreplay && nswallow < 16; i++) swallow[nswallow++] = replay[i][0] | replay[i][1] << 8;
            pthread_mutex_unlock(&q_mu);
            LOGI("bt", "firmware BD address %02X:%02X:%02X:%02X:%02X:%02X -> Pronto NVM tag + Reset (+%u replayed)",
                 p[4], p[5], p[6], p[7], p[8], p[9], nreplay);
            if (smd_write(fd_cmd, c, 12) < 0 || smd_write(fd_cmd, rst, 3) < 0) LOGW("bt", "smd3 write: %s", strerror(errno));
            for (unsigned i = 0; i < nreplay; i++)
                if (smd_write(fd_cmd, replay[i], 3u + replay[i][2]) < 0) LOGW("bt", "smd3 write: %s", strerror(errno));
        }
        static int addr_seen;
        if (op == 0xFF36) { nreplay = 0; addr_seen = 0; chip_up = 1; acl_n = 0; }      /* first command of the BTSB script: chip power-up */
        if (op == 0xFC06) addr_seen = 1;
        if (!addr_seen && (op >> 10) != 0x3F && op != 0x0C03 && nreplay < 8 && n - 1 <= 40)
            memcpy(replay[nreplay++], p + 1, n - 1);  /* standard setup sent before the address (class, timeouts...) */
        if ((op >> 10) == 0x3F) {                        /* vendor (PMB8761): answer locally */
            st_vendor++;
            uint8_t ok = 0;
            cmd_complete(op, &ok, 1);
            return;
        }
        if (backend == 2) { fake_cmd(p + 1, n - 1); return; }
        if (backend == 1 && smd_write(fd_cmd, p + 1, n - 1) != (ssize_t)(n - 1))
            LOGW("bt", "smd3 write: %s", strerror(errno));
        return;
    }
    if (p[0] == 0x02) {                                  /* ACL */
        st_acl_tx++;
        if (bt_log) hexlog("acl>", p + 1, n - 1);
        if (backend == 1 && smd_write(fd_acl, p + 1, n - 1) != (ssize_t)(n - 1))
            LOGW("bt", "smd2 write: %s", strerror(errno));
        if (backend == 2) {                               /* completed packets */
            uint8_t e[7] = { 0x13, 5, 1, p[1], (uint8_t)(p[2] & 0x0F), 1, 0 };
            evt_to_guest(e, 7);
        }
        return;
    }
    hexlog("tx?", p, n);
}

static void tx_byte(uint8_t b)
{
    u.tx_bytes++;
    if (u.pk_n == 0) {
        switch (b) {
        case 0x01: u.pk_need = 4; break;
        case 0x02: u.pk_need = 5; break;
        case 0x03: u.pk_need = 4; break;
        case 0x32: { uint8_t a = 0x33; if (backend) q_put(&a, 1); LOGD("bt", "HCILL wake-up ind -> ack"); return; }
        case 0x30: case 0x31: case 0x33: LOGD("bt", "HCILL 0x%02x", b); return;
        default:
            if (log_once(0x4254000000ull | b)) LOGW("bt", "tx: stray byte %02x", b);
            return;
        }
    }
    if (u.pk_n < sizeof u.pk) u.pk[u.pk_n] = b;
    u.pk_n++;
    if (u.pk_n == u.pk_need) {
        if (u.pk[0] == 0x01 && u.pk_n == 4) u.pk_need = 4 + u.pk[3];
        else if (u.pk[0] == 0x02 && u.pk_n == 5) u.pk_need = 5 + (u.pk[3] | u.pk[4] << 8);
        else if (u.pk[0] == 0x03 && u.pk_n == 4) u.pk_need = 4 + u.pk[3];
    }
    if (u.pk_n >= u.pk_need) {
        if (u.pk_n <= sizeof u.pk) tx_packet(u.pk, u.pk_n);
        else LOGW("bt", "tx packet too long (%u)", u.pk_n);
        u.pk_n = 0;
    }
}

/* ------------------------------------------------------------------ USART1 model */
static unsigned rx_level(void)
{
    unsigned l = (u.rxfcon & USART_RXFCON_RXFITL) >> 8;
    return l < 1 ? 1 : l > FIFO ? FIFO : l;
}
static bool rx_fifo_on(void) { return u.rxfcon & USART_RXFCON_RXFEN; }
static unsigned fifo_fill(void) { return u.rx_n < FIFO ? u.rx_n : FIFO; }

static bool rx_irq_cond(void)
{
    if (!u.rx_n || !(u.con & USART_CON_REN)) return false;
    if (rx_fifo_on() && !(u.rxfcon & USART_RXFCON_RXTMEN)) return u.rx_n >= rx_level();
    return true;
}

static void rx_update(void)
{
    if (rx_irq_cond()) pmod_srb_set_isr(&u.srb, USART_ISR_RX);
    else if (u.rx_n && u.tmo && (u.con & USART_CON_REN)) pmod_srb_set_isr(&u.srb, USART_ISR_TMO);
    if ((u.dmae & USART_DMAE_RX) && u.rx_n) dmac_kick();
}

static uint8_t rx_pop(void)
{
    if (!u.rx_n) return 0;
    uint8_t b = u.rx[u.rx_r];
    u.rx_r = (u.rx_r + 1) % RXBUF;
    u.rx_n--;
    return b;
}

static void tick(void *o)
{
    unsigned moved = 0;
    pthread_mutex_lock(&q_mu);
    if (q_n && (u.con & USART_CON_REN) && pmod_clc_enabled(&u.clc)) {
        unsigned n = q_n;
        if (n > RXBUF - u.rx_n) n = RXBUF - u.rx_n;
        for (unsigned i = 0; i < n; i++) u.rx[(u.rx_r + u.rx_n + i) % RXBUF] = q[i];
        u.rx_n += n;
        memmove(q, q + n, q_n - n);
        q_n -= n;
        moved = n;
    }
    pthread_mutex_unlock(&q_mu);
    if (backend == 2 && fake_inq_end && host_now_ns() >= fake_inq_end) {
        fake_inq_end = 0;
        uint8_t e[3] = { 0x01, 1, 0 };
        evt_to_guest(e, 3);
    }
    if (moved) u.rx_bytes += moved;
    if (u.rx_n) rx_update();
    pthread_mutex_lock(&q_mu);
    bool busy = q_n || u.rx_n || fake_inq_end;
    pthread_mutex_unlock(&q_mu);
    tick_rate(busy);
}

static uint32_t u_read(void *o, uint32_t off, unsigned size)
{
    uint32_t a = off & ~3u, v = 0;
    switch (a) {
    case USART_CLC: v = pmod_clc_get(&u.clc); break;
    case USART_PISEL: v = u.pisel; break;
    case USART_ID: v = 0x000044F1; break;
    case USART_CON: v = u.con; break;
    case USART_BG: v = u.bg; break;
    case USART_FDV: v = u.fdv; break;
    case USART_PMW: v = u.pmw; break;
    case USART_TXB: v = u.txb; break;
    case USART_RXB:
        v = rx_pop();
        if (rx_irq_cond() && (u.rxfcon & USART_RXFCON_RXTMEN)) pmod_srb_set_isr(&u.srb, USART_ISR_RX);
        break;
    case USART_ABCON: v = u.abcon; break;
    case USART_ABSTAT: v = u.abstat; break;
    case USART_RXFCON: v = u.rxfcon; break;
    case USART_TXFCON: v = u.txfcon; break;
    case USART_FSTAT: v = fifo_fill(); break;                     /* TX FIFO always empty */
    case USART_FCCON: v = u.fccon; break;
    case USART_FCSTAT: v = (u.cts ? USART_FCSTAT_CTS : 0) | USART_FCSTAT_RTS; break;
    case USART_IMSC: v = pmod_srb_imsc(&u.srb); break;
    case USART_RIS: v = pmod_srb_ris(&u.srb); break;
    case USART_MIS: v = pmod_srb_mis(&u.srb); break;
    case USART_DMAE: v = u.dmae; break;
    case USART_TMO: v = u.tmo; break;
    default: v = 0; break;
    }
    if (u.trace) { u.trace--; LOGI("btu", "R %02x -> %08x pc=%08x", a, v, bus_cur_pc); }
    return pmod_rd_sub(v, off, size);
}

static void u_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    uint32_t a = off & ~3u;
    uint32_t v = val;   /* the driver uses 32-bit accesses */
    if (u.trace && a != USART_TXB) { u.trace--; LOGI("btu", "W %02x <- %08x pc=%08x", a, v, bus_cur_pc); }
    switch (a) {
    case USART_CLC: pmod_clc_set(&u.clc, v); break;
    case USART_PISEL: u.pisel = v; break;
    case USART_CON:
        if ((v & USART_CON_CON_R) && !(u.con & USART_CON_CON_R)) { u.cts = false; htimer_mod_in(u.cts_t, 5000000ull); }
        if (!(v & USART_CON_CON_R) && (u.con & USART_CON_CON_R)) { chip_up = 0; acl_n = 0; }   /* driver closed: BT off */
        {   /* REN and the error flags are hardware-modified (WHBCON), as in pmb887x-emu */
            const uint32_t hw = USART_CON_REN | USART_CON_PE | USART_CON_FE | USART_CON_OE;
            u.con = (u.con & hw) | (v & ~hw);
        }
        break;
    case USART_BG: u.bg = v; break;
    case USART_FDV: u.fdv = v; break;
    case USART_PMW: u.pmw = v; break;
    case USART_TXB:
        u.txb = v & 0x1FF;
        tx_byte((uint8_t)v);
        pmod_srb_set_isr(&u.srb, USART_ISR_TB | USART_ISR_TX);
        break;
    case USART_ABCON: u.abcon = v; break;
    case USART_ABSTAT: u.abstat = v; break;
    case USART_RXFCON:
        u.rxfcon = v & ~USART_RXFCON_RXFFLU;
        if (v & USART_RXFCON_RXFFLU) { /* flush only the visible FIFO part: keep host data (no loss) */ }
        break;
    case USART_TXFCON: u.txfcon = v & ~USART_TXFCON_TXFFLU; if (v & USART_TXFCON_TXFFLU) pmod_srb_set_isr(&u.srb, USART_ISR_TB); break;
    case USART_WHBCON:
        if (v & USART_WHBCON_CLRREN) u.con &= ~USART_CON_REN;
        if (v & USART_WHBCON_SETREN) u.con |= USART_CON_REN;
        if (v & USART_WHBCON_CLRPE) u.con &= ~USART_CON_PE;
        if (v & USART_WHBCON_CLRFE) u.con &= ~USART_CON_FE;
        if (v & USART_WHBCON_CLROE) u.con &= ~USART_CON_OE;
        break;
    case USART_WHBABCON:
        if (v & USART_WHBABCON_CLRABEN) u.abcon &= ~USART_ABCON_ABEN;
        if (v & USART_WHBABCON_SETABEN) u.abcon |= USART_ABCON_ABEN;
        break;
    case USART_WHBABSTAT: u.abstat &= ~(v & 0x1F); u.abstat |= (v >> 5) & 0x1F; break;
    case USART_FCCON: u.fccon = v; break;
    case USART_IMSC: pmod_srb_set_imsc(&u.srb, v); break;
    case USART_ICR: pmod_srb_set_icr(&u.srb, v); break;
    case USART_ISR: pmod_srb_set_isr(&u.srb, v); break;
    case USART_DMAE:
        u.dmae = v;
        if (v) dmac_kick();
        break;
    case USART_TMO: u.tmo = v; break;
    default: break;
    }
    if (a == USART_ICR || a == USART_CON || a == USART_WHBCON || a == USART_RXFCON || a == USART_IMSC) {
        if (u.rx_n) rx_update();
    }
}
static const mmio_ops_t u_ops = { u_read, u_write };

static void cts_rise(void *o)
{
    if (u.cts) return;
    u.cts = true;
    LOGI("btu", "CTS active (chip ready)");
    /* this firmware takes CTS changes on RIS bit 6 / VIC 32 (handler A0534AA8 reads FCSTAT.CTS: 1 -> event 8 = XON) */
    pmod_srb_set_isr(&u.srb, USART_ISR_CTS | USART_ISR_ABSTART);
    const char *h = getenv("EL71_BT_HELLO");      /* experiment: bytes the chip sends after power-up */
    if (h) {
        uint8_t b[64]; unsigned n = 0;
        while (n < sizeof b && h[0] && h[1]) { unsigned x; if (sscanf(h, "%2x", &x) != 1) break; b[n++] = (uint8_t)x; h += 2; }
        q_put(b, n);
        LOGI("btu", "hello %u bytes queued", n);
    }
}

/* ------------------------------------------------------------------ DMA requests */
static uint32_t d_tx_want(void *o) { return (u.dmae & USART_DMAE_TX) ? 0x10000 : 0; }
static void d_tx_push(void *o, uint32_t v, unsigned w) { for (unsigned i = 0; i < w; i++) tx_byte((uint8_t)(v >> (8 * i))); }
static bool d_tx_last(void *o) { return true; }
static uint32_t d_rx_avail(void *o) { return (u.dmae & USART_DMAE_RX) && (u.con & USART_CON_REN) ? u.rx_n : 0; }
static uint32_t d_rx_pop(void *o, unsigned w)
{
    uint32_t v = 0;
    for (unsigned i = 0; i < w; i++) v |= (uint32_t)rx_pop() << (8 * i);
    return v;
}
static const dmac_periph_t d_tx = { "USART1 TX", d_tx_want, d_tx_push, d_tx_last, NULL, NULL, NULL };
static const dmac_periph_t d_rx = { "USART1 RX", NULL, NULL, NULL, d_rx_avail, d_rx_pop, NULL };

/* ------------------------------------------------------------------ device */
static void bt_reset(void)
{
    pmod_clc_init(&u.clc);
    pmod_srb_init(&u.srb, lines, 8);
    u.con = u.bg = u.fdv = u.pmw = u.txb = u.abcon = u.abstat = u.rxfcon = u.txfcon = u.fccon = u.dmae = u.tmo = 0;
    u.rx_r = u.rx_n = 0;
    u.pk_n = 0;
    const char *e = getenv("EL71_BT_HWDET");     /* experiment: HW_DET_BLUETOOTH level */
    if (e) gpio_set_input(GPIO_PIN_HW_DET_BT, atoi(e));
}

static int bt_init(void)
{
    const char *e = getenv("EL71_BT");
    backend = !e || !strcmp(e, "off") || !strcmp(e, "0") ? 0 : !strcmp(e, "fake") ? 2 : 1;
    e = getenv("EL71_BT_LOG");
    bt_log = e && *e == '1';
    e = getenv("EL71_BT_TRACE");
    u.trace = e ? (unsigned)atoi(e) : 0;
    e = getenv("EL71_BT_DMA");          /* "tx,rx" DMAC request numbers */
    if (e) {
        unsigned t = 99, r = 99;
        sscanf(e, "%u,%u", &t, &r);
        if (t < 16) dmac_periph_register(t, &d_tx);
        if (r < 16) dmac_periph_register(r, &d_rx);
    } else {
        if (USART1_DMA_REQ_TX < 16) dmac_periph_register(USART1_DMA_REQ_TX, &d_tx);
        if (USART1_DMA_REQ_RX < 16) dmac_periph_register(USART1_DMA_REQ_RX, &d_rx);
    }
    bt_reset();
    u.cts_t = htimer_new("btcts", cts_rise, NULL);
    if (mmio_map(PMB8876_USART1_BASE, 0x100, &u_ops, &u, "usart1")) return -1;
    if (backend == 1 && smd_open()) backend = 0;
    if (backend == 1 && btpad_init(&pad_io)) btpad_start();   /* bonded BLE gamepad (EL71_PAD) */
    if (backend) {
        u.tick = htimer_new("bt", tick, NULL);
        tick_rate(true);
    }
    LOGI("bt", "USART1 BT bridge: backend %s", backend == 1 ? "smd (Pronto)" : backend == 2 ? "fake" : "none");
    return 0;
}

static void bt_fini(void)
{
    btpad_fini();
    if (backend == 1) smd_close();
    LOGI("bt", "stats: cmds %llu (vendor %llu) evts %llu acl tx %llu rx %llu, uart tx %llu rx %llu bytes",
         (unsigned long long)st_cmd, (unsigned long long)st_vendor, (unsigned long long)st_evt,
         (unsigned long long)st_acl_tx, (unsigned long long)st_acl_rx, (unsigned long long)u.tx_bytes,
         (unsigned long long)u.rx_bytes);
}

/* prio 24: before misc_periph (25), which leaves USART1 to this file */
EL71_DEVICE(btuart, .init = bt_init, .reset = bt_reset, .fini = bt_fini, .prio = 24);
