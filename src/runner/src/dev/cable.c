/* dev/cable.c — USART0 F1000000 (IRQ 4-11) = the EL71 data-cable connector, as a TCP byte stream ("OBEX over the
 * cable", 2026-12-06).  Replaces the zero register file of misc_periph.c for USART0.
 *
 * Model: port of pmb887x-emu qemu/hw/arm/pmb887x/usart.c (GPL-2.0) without bit timing:
 *   TX: a TXB write leaves at once (TB/TX events), bytes go to the host client (and are logged per line at debug
 *       level as before, tag "uart0");
 *   RX: host bytes wait in a ring; thread F moves them into the RX FIFO (1 or 8 entries, RXFCON) from a 1 ms timer
 *       and after every RXB read, limited to a byte budget per ms (EL71_CABLE_RATE bytes/s, default 46000 —
 *       the firmware's serial buffers were sized for 115200..460800 baud);
 *   autobaud (ABCON.ABEN): "AT"/"at" only sets ABSTAT (lower case = "at", as the emu), then ABDET; other bytes wait
 *   up to 300 ms for the firmware to switch the detector off, then are dropped.
 *   DMA (DMAE) is not modelled (the EL71 AT/OBEX driver uses PIO; a DMAE write is logged).
 * Host side: env EL71_CABLE=PORT (or HOST:PORT; default host 127.0.0.1) -> thread "cable" listens there, one client at
 * a time ("cable plugged" while connected).
 * Cable detect: the firmware sees the DCA-510 data cable through the slot lines AC_RX/AC_RTS (GPIO inputs, 1 = cable).
 *   An attached accessory makes it lock the vibra (A0544C30 "Vibra locked"; the user saw "DCA" in his status all the time
 *   because the pins were fixed at 1 as on the emu board).  Now both are 1 only while a client is connected
 *   (EL71_CABLE_PLUG=auto, default) or never (EL71_CABLE_PLUG=off: el71.sh with /data/local/el71n/NO_CABLE); applied
 *   on thread F from the 1 ms tick.  Without EL71_CABLE the model behaves like the old stub (TX logged,
 * nothing received).  EL71_CABLE_TRACE=1 journals register writes and the byte stream (hex) at INFO. */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>
#include "dev.h"
#include "decode.h"
#include "ipc.h"
#include "log.h"
#include "pmb_mod.h"
#include "sysregs.h"
#include "timers.h"

#define FIFO_MAX 8
#define RING 65536

typedef struct { uint8_t b[RING]; unsigned rd, wr; } ring_t;   /* rd/wr free-running */
static inline unsigned ring_used(const ring_t *r) { return r->wr - r->rd; }

static struct {
    pmod_clc_t clc;
    pmod_srb_t srb;
    uint32_t pisel, con, bg, fdv, pmw, txb, abcon, abstat, rxfcon, txfcon, whbcon, fccon, tmo, dmae;
    uint16_t rxf[FIFO_MAX];
    unsigned rxn;
    int ab_pending;            /* autobaud done, input held until ICR.ABDET (+ a short pause for the reconfig) */
    uint64_t hold_until, ab_hold, ab_dropped;
    /* line log */
    char line[256];
    unsigned nline;
    uint64_t tx_bytes, rx_bytes;
    /* host link */
    int enabled, trace;
    unsigned rate;             /* bytes per second into the FIFO */
    unsigned budget;           /* bytes left in the current ms */
    uint64_t budget_ms;
    pthread_mutex_t mu;
    ring_t rx, tx;             /* rx: host -> fw, tx: fw -> host */
    int connected;
    int plugged, plug_off;              /* cable detect lines state (thread F); EL71_CABLE_PLUG=off */
    int wake[2];
    htimer_t *tick, *txdone;
    uint64_t n_conn, tx_drop;
} u = { .mu = PTHREAD_MUTEX_INITIALIZER, .wake = { -1, -1 } };

static const int usart0_lines[8] = { 4, 5, 6, 7, 8, 9, 10, 11 };

/* ---------------------------------------------------------------- FIFO helpers (thread F) */
static unsigned rx_cap(void) { return (u.rxfcon & USART_RXFCON_RXFEN) ? FIFO_MAX : 1; }

static bool rx_irq_cond(void)
{
    if (u.rxfcon & USART_RXFCON_RXFEN) {
        if (u.rxfcon & USART_RXFCON_RXTMEN) return u.rxn > 0;
        unsigned lvl = (u.rxfcon & USART_RXFCON_RXFITL) >> USART_RXFCON_RXFITL_SHIFT;
        if (lvl < 1) lvl = 1;
        if (lvl > FIFO_MAX) lvl = FIFO_MAX;
        return u.rxn >= lvl;
    }
    return u.rxn > 0;
}

static void trace_bytes(const char *dir, const uint8_t *p, unsigned n)
{
    char b[3 * 48 + 1];
    unsigned k = 0;
    for (unsigned i = 0; i < n && i < 48; i++) k += snprintf(b + k, sizeof b - k, "%02x ", p[i]);
    LOGI("cable", "%s %u: %s%s", dir, n, b, n > 48 ? "..." : "");
}

static int budget_take(void)
{
    uint64_t ms = host_now_ns() / 1000000u;
    if (ms != u.budget_ms) { u.budget_ms = ms; u.budget = u.rate / 1000u ? u.rate / 1000u : 1; }
    if (!u.budget) return 0;
    u.budget--;
    return 1;
}

static bool can_receive(void)
{
    if (!pmod_clc_enabled(&u.clc) || u.ab_pending) return false;
    if (u.hold_until && host_now_ns() < u.hold_until) return false;
    if (!(u.con & USART_CON_REN) && !(u.abcon & USART_ABCON_ABEN)) return false;
    return true;
}

/* move pending host bytes into the FIFO; returns bytes taken */
static unsigned rx_pump(void)
{
    if (!u.enabled || !can_receive()) return 0;
    uint8_t tmp[FIFO_MAX + 2];
    unsigned n = 0;
    pthread_mutex_lock(&u.mu);
    while (ring_used(&u.rx) && n < sizeof tmp) {
        if (u.abcon & USART_ABCON_ABEN) {
            /* the detector only recognises "at"/"AT": the first char must be A/a, the second T/t.  Anything else
             * (e.g. OBEX data sent before the firmware switched the detector off) is held for up to 300 ms and then
             * dropped, as the hardware would lose it */
            uint8_t c = u.rx.b[u.rx.rd % RING];
            bool first = u.abstat & USART_ABSTAT_DETWAIT;
            bool ok = first ? (c == 'A' || c == 'a') : (c == 'T' || c == 't');
            if (!ok && !first && (c == 'A' || c == 'a')) { u.rx.rd++; tmp[n++] = c; continue; }   /* "AAT" */
            if (!ok) {
                uint64_t now = host_now_ns();
                if (!u.ab_hold) { u.ab_hold = now; break; }
                if (now - u.ab_hold < 300000000ull) break;
                u.ab_hold = 0;
                u.rx.rd++;
                u.ab_dropped++;
                if (!first) u.abstat = USART_ABSTAT_DETWAIT;
                continue;
            }
            u.ab_hold = 0;
            if (!budget_take()) break;
            u.rx.rd++;
            tmp[n++] = c;
            if (first) {
                u.abstat = (c >= 'a' && c <= 'z') ? USART_ABSTAT_FCSDET : USART_ABSTAT_FCCDET;
                continue;
            }
            u.abstat |= (c >= 'a' && c <= 'z') ? USART_ABSTAT_SCSDET : USART_ABSTAT_SCCDET;
            u.abcon &= ~USART_ABCON_ABEN;
            if (u.abcon & USART_ABCON_ABDETEN) { u.ab_pending = 1; pmod_srb_set_isr(&u.srb, USART_ISR_ABDET); }
            if (u.trace) LOGI("cable", "autobaud detected (abstat %02x)", u.abstat);
            break;
        }
        if (u.rxn >= rx_cap()) break;
        if (!budget_take()) break;
        uint8_t c = u.rx.b[u.rx.rd++ % RING];
        tmp[n++] = c;
        u.rxf[u.rxn++] = c;
    }
    pthread_mutex_unlock(&u.mu);
    if (n) {
        u.rx_bytes += n;
        if (u.trace) trace_bytes("rx", tmp, n);
        if (u.tmo) pmod_srb_set_isr(&u.srb, USART_ISR_TMO);
        if (rx_irq_cond()) pmod_srb_set_isr(&u.srb, USART_ISR_RX);
    }
    return n;
}

/* ---------------------------------------------------------------- TX */
static void tx_byte(uint8_t ch)
{
    u.tx_bytes++;
    if (u.enabled) {
        pthread_mutex_lock(&u.mu);
        if (u.connected) {
            if (ring_used(&u.tx) < RING) u.tx.b[u.tx.wr++ % RING] = ch;
            else u.tx_drop++;
        }
        pthread_mutex_unlock(&u.mu);
    }
    if (ch == '\n' || ch == '\r' || u.nline >= sizeof u.line - 1) {
        if (u.nline) { u.line[u.nline] = 0; LOGD("uart0", "%s", u.line); }
        u.nline = 0;
        if (ch == '\n' || ch == '\r') return;
    }
    u.line[u.nline++] = (ch >= 0x20 && ch < 0x7F) ? (char)ch : '.';
}

static void tx_flush_signal(void)
{
    if (u.enabled && u.wake[1] >= 0) { char c = 1; ssize_t r = write(u.wake[1], &c, 1); (void)r; }
}

/* ---------------------------------------------------------------- registers */
static void update_state(void)
{
    if ((u.rxfcon & USART_RXFCON_RXFEN) && (u.rxfcon & USART_RXFCON_RXFFLU)) { u.rxn = 0; u.rxfcon &= ~USART_RXFCON_RXFFLU; }
    if ((u.txfcon & USART_TXFCON_TXFEN) && (u.txfcon & USART_TXFCON_TXFFLU)) {
        u.txfcon &= ~USART_TXFCON_TXFFLU;
        pmod_srb_set_isr(&u.srb, USART_ISR_TB);
    }
    if (!pmod_clc_enabled(&u.clc)) u.rxn = 0;
    if (u.whbcon) {
        if (u.whbcon & USART_WHBCON_CLRREN) u.con &= ~USART_CON_REN;
        if (u.whbcon & USART_WHBCON_SETREN) u.con |= USART_CON_REN;
        if (u.whbcon & USART_WHBCON_CLRPE) u.con &= ~USART_CON_PE;
        if (u.whbcon & USART_WHBCON_SETPE) u.con |= USART_CON_PE;
        if (u.whbcon & USART_WHBCON_CLRFE) u.con &= ~USART_CON_FE;
        if (u.whbcon & USART_WHBCON_SETFE) u.con |= USART_CON_FE;
        if (u.whbcon & USART_WHBCON_CLROE) u.con &= ~USART_CON_OE;
        if (u.whbcon & USART_WHBCON_SETOE) u.con |= USART_CON_OE;
        u.whbcon = 0;
    }
}

static uint32_t reg_read(uint32_t a)
{
    switch (a) {
    case USART_CLC: return pmod_clc_get(&u.clc);
    case USART_PISEL: return u.pisel;
    case USART_ID: return 0x000044F1;
    case USART_CON: return u.con;
    case USART_BG: return u.bg;
    case USART_FDV: return u.fdv;
    case USART_PMW: return u.pmw;
    case USART_TXB: return u.txb;
    case USART_RXB: {
        uint32_t v = 0;
        if (u.rxn) {
            v = u.rxf[0];
            memmove(u.rxf, u.rxf + 1, (u.rxn - 1) * sizeof u.rxf[0]);
            u.rxn--;
            if (!u.rxn) rx_pump();                         /* refill at once (budget permitting) */
            else if ((u.rxfcon & USART_RXFCON_RXTMEN)) pmod_srb_set_isr(&u.srb, USART_ISR_RX);
        }
        return v;
    }
    case USART_ABCON: return u.abcon;
    case USART_ABSTAT: return u.abstat;
    case USART_RXFCON: return u.rxfcon;
    case USART_TXFCON: return u.txfcon;
    case USART_FSTAT: return (u.rxfcon & USART_RXFCON_RXFEN) ? (u.rxn << USART_FSTAT_RXFFL_SHIFT) : 0;
    case USART_WHBCON: return 0;
    case USART_WHBABCON: return 0;
    case USART_WHBABSTAT: return 0;
    case USART_FCCON: return u.fccon;
    case USART_FCSTAT: return 0;
    case USART_IMSC: return pmod_srb_imsc(&u.srb);
    case USART_RIS: return pmod_srb_ris(&u.srb);
    case USART_MIS: return pmod_srb_mis(&u.srb);
    case USART_DMAE: return u.dmae;
    case USART_TMO: return u.tmo;
    }
    return 0;
}

static void reg_write(uint32_t a, uint32_t v)
{
    if (u.trace >= 2) LOGI("cable", "W %02x <- %08x pc=%08x ris=%02x imsc=%02x", a, v, bus_cur_pc, pmod_srb_ris(&u.srb),
                           pmod_srb_imsc(&u.srb));
    else if (u.trace && a != USART_TXB && (a == USART_WHBABCON || a == USART_ABCON || a == USART_CON || a == USART_BG ||
                                      log_once(0xCAB1E00000000000ull | ((uint64_t)a << 32) | v)))
        LOGI("cable", "W %02x <- %08x pc=%08x", a, v, bus_cur_pc);
    switch (a) {
    case USART_CLC: pmod_clc_set(&u.clc, v); update_state(); break;
    case USART_PISEL: u.pisel = v & 1; break;
    case USART_CON: {
        uint32_t hw = USART_CON_REN | USART_CON_PE | USART_CON_FE | USART_CON_OE;
        u.con = (v & ~hw) | (u.con & hw);                        /* as the emu: REN/PE/FE/OE via WHBCON only */
        break;
    }
    case USART_BG: u.bg = v; break;
    case USART_FDV: u.fdv = v; break;
    case USART_PMW: u.pmw = v; break;
    case USART_TXB:
        u.txb = v & 0x1FF;
        tx_byte(v & 0xFF);
        tx_flush_signal();
        /* TX/TB events: ~one character time after the LAST written byte (re-armed on every write), never inside
         * the TXB write.  The EL71 driver writes a burst, clears TX in ICR and waits for the hardware "sent" event;
         * an event raised synchronously or too early is wiped by that ICR and the transfer stalls (seen: GET of a
         * file hung after ~7 KB until the PC sent something) */
        htimer_mod_in(u.txdone, 100000);
        break;
    case USART_ABCON: u.abcon = v; break;
    case USART_RXFCON: {
        bool o = u.rxfcon & USART_RXFCON_RXFEN, n = v & USART_RXFCON_RXFEN;
        if (o != n) u.rxn = 0;
        u.rxfcon = v;
        update_state();
        break;
    }
    case USART_TXFCON: {
        bool otm = (u.txfcon & USART_TXFCON_TXTMEN) && (u.txfcon & USART_TXFCON_TXFEN);
        bool ntm = (v & USART_TXFCON_TXTMEN) && (v & USART_TXFCON_TXFEN);
        u.txfcon = v;
        if (!otm && ntm) pmod_srb_set_isr(&u.srb, USART_ISR_TB);
        update_state();
        break;
    }
    case USART_WHBCON: u.whbcon = v; update_state(); break;
    case USART_WHBABCON:
        if (v & USART_WHBABCON_SETABEN) { u.abcon |= USART_ABCON_ABEN; u.abstat = USART_ABSTAT_DETWAIT; u.ab_pending = 0; }
        if (v & USART_WHBABCON_CLRABEN) { u.abcon &= ~USART_ABCON_ABEN; u.ab_hold = 0; }
        break;
    case USART_WHBABSTAT: {
        uint32_t m = USART_ABSTAT_FCSDET | USART_ABSTAT_FCCDET | USART_ABSTAT_SCSDET | USART_ABSTAT_SCCDET |
                     USART_ABSTAT_DETWAIT;
        u.abstat &= ~(v & m);
        u.abstat |= (v >> USART_WHBABSTAT_SETFCSDET_SHIFT) & m;
        break;
    }
    case USART_FCCON: u.fccon = v; break;
    case USART_IMSC: pmod_srb_set_imsc(&u.srb, v); break;
    case USART_ICR:
        pmod_srb_set_icr(&u.srb, v);
        if ((v & USART_ICR_ABDET) && u.ab_pending) { u.ab_pending = 0; u.hold_until = host_now_ns() + 3000000; }
        /* level-like sources stay asserted while their condition holds */
        if ((v & USART_ICR_RX) && rx_irq_cond()) pmod_srb_set_isr(&u.srb, USART_ISR_RX);
        break;
    case USART_ISR: pmod_srb_set_isr(&u.srb, v); break;
    case USART_DMAE:
        u.dmae = v;
        if (v && log_once(0xCAB1E0D000000000ull | v)) LOGW("cable", "USART0 DMAE <- %08x: DMA not modelled", v);
        break;
    case USART_TMO: u.tmo = v; break;
    }
}

static uint32_t usart_read(void *o, uint32_t off, unsigned size)
{
    uint32_t a = off & ~3u;
    return pmod_rd_sub(reg_read(a), off, size);
}
static void usart_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    uint32_t a = off & ~3u;
    if (size != 4 && a != USART_TXB) val = pmod_wr_sub(reg_read(a), off, val, size);
    reg_write(a, val);
}
static const mmio_ops_t usart_ops = { usart_read, usart_write };

static void txdone(void *o)
{
    (void)o;
    pmod_srb_set_isr(&u.srb, USART_ISR_TB | USART_ISR_TX);
}

/* ---------------------------------------------------------------- host thread */
static void tick(void *o)
{
    (void)o;
    int want = u.connected && !u.plug_off;
    if (want != u.plugged) {            /* cable detect lines (thread F, like every other GPIO input change) */
        u.plugged = want;
        gpio_set_input(GPIO_PIN_AC_RX, want);
        gpio_set_input(GPIO_PIN_AC_RTS, want);
        if (!want) {                    /* RX line falls to 0 = a break on the receiver; CTS drops */
            if (u.con & USART_CON_FEN) u.con |= USART_CON_FE;
            pmod_srb_set_isr(&u.srb, USART_ISR_ERR | USART_ISR_CTS);
        }
        LOGI("cable", "cable detect lines AC_RX/AC_RTS -> %d (%s)", want, want ? "data cable plugged" : "nothing plugged");
    }
    if (u.rxn < rx_cap() || (u.abcon & USART_ABCON_ABEN)) rx_pump();
    else if (rx_irq_cond()) pmod_srb_set_isr(&u.srb, USART_ISR_RX);
}

static void *cable_thread(void *arg)
{
    struct sockaddr_in *sa = arg;
    int ls = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0), one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    for (int i = 0;; i++) {             /* a previous runner may still be shutting down: retry for a minute */
        if (ls >= 0 && !bind(ls, (struct sockaddr *)sa, sizeof *sa) && !listen(ls, 1)) break;
        if (ls < 0 || i == 60) {
            LOGE("cable", "listen %s:%u: %s", inet_ntoa(sa->sin_addr), ntohs(sa->sin_port), strerror(errno));
            return NULL;
        }
        if (i == 0) LOGW("cable", "listen %s:%u: %s, retrying", inet_ntoa(sa->sin_addr), ntohs(sa->sin_port),
                         strerror(errno));
        sleep(1);
    }
    LOGI("cable", "data cable (USART0) on tcp %s:%u", inet_ntoa(sa->sin_addr), ntohs(sa->sin_port));
    for (;;) {
        int c = accept4(ls, NULL, NULL, SOCK_CLOEXEC);
        if (c < 0) { if (errno == EINTR) continue; LOGE("cable", "accept: %s", strerror(errno)); usleep(100000); continue; }
        setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
        fcntl(c, F_SETFL, O_NONBLOCK);
        pthread_mutex_lock(&u.mu);
        u.rx.rd = u.rx.wr = 0;
        u.tx.rd = u.tx.wr = 0;
        u.connected = 1;
        u.n_conn++;
        pthread_mutex_unlock(&u.mu);
        LOGI("cable", "client connected (cable plugged)");
        uint8_t buf[4096];
        for (;;) {
            pthread_mutex_lock(&u.mu);
            unsigned room = RING - ring_used(&u.rx), pend = ring_used(&u.tx);
            pthread_mutex_unlock(&u.mu);
            struct pollfd p[2] = { { c, (room >= sizeof buf ? POLLIN : 0) | (pend ? POLLOUT : 0), 0 },
                                   { u.wake[0], POLLIN, 0 } };
            int r = poll(p, 2, room >= sizeof buf ? -1 : 2);
            if (r < 0 && errno != EINTR) break;
            if (p[1].revents & POLLIN) { char b[64]; while (read(u.wake[0], b, sizeof b) > 0) {} }
            if (p[0].revents & (POLLERR | POLLHUP | POLLNVAL) && !(p[0].revents & POLLIN)) break;
            if (p[0].revents & POLLIN) {
                ssize_t n = read(c, buf, sizeof buf);
                if (n == 0 || (n < 0 && errno != EAGAIN && errno != EINTR)) break;
                if (n > 0) {
                    pthread_mutex_lock(&u.mu);
                    for (ssize_t i = 0; i < n; i++) u.rx.b[u.rx.wr++ % RING] = buf[i];
                    pthread_mutex_unlock(&u.mu);
                }
            }
            /* send everything pending */
            pthread_mutex_lock(&u.mu);
            unsigned n = ring_used(&u.tx);
            if (n > sizeof buf) n = sizeof buf;
            for (unsigned i = 0; i < n; i++) buf[i] = u.tx.b[(u.tx.rd + i) % RING];
            pthread_mutex_unlock(&u.mu);
            if (n) {
                ssize_t w = write(c, buf, n);
                if (w < 0 && errno != EAGAIN && errno != EINTR) break;
                if (w > 0) {
                    if (u.trace) trace_bytes("tx", buf, (unsigned)w);
                    pthread_mutex_lock(&u.mu);
                    u.tx.rd += (unsigned)w;
                    pthread_mutex_unlock(&u.mu);
                }
            }
        }
        pthread_mutex_lock(&u.mu);
        u.connected = 0;
        pthread_mutex_unlock(&u.mu);
        close(c);
        LOGI("cable", "client disconnected (cable unplugged); rx %llu tx %llu bytes so far",
             (unsigned long long)u.rx_bytes, (unsigned long long)u.tx_bytes);
    }
    return NULL;
}

/* ---------------------------------------------------------------- registration */
static void cable_reset(void)
{
    pmod_clc_init(&u.clc);
    pmod_clc_set(&u.clc, MOD_CLC_DISR);
    pmod_srb_init(&u.srb, usart0_lines, 8);
    u.pisel = u.con = u.bg = u.fdv = u.pmw = u.txb = u.abcon = u.abstat = 0;
    u.rxfcon = 1u << USART_RXFCON_RXFITL_SHIFT;
    u.txfcon = 1u << USART_TXFCON_TXFITL_SHIFT;
    u.whbcon = u.fccon = u.tmo = u.dmae = 0;
    u.rxn = 0;
    u.ab_pending = 0;
    u.nline = 0;
    u.plugged = 0;                      /* gpio reset: detect lines 0 */
}

static int cable_init(void)
{
    if (mmio_map(PMB8876_USART0_BASE, 0x100, &usart_ops, &u, "usart0")) return -1;
    /* process-wide: a write to a closed socket/pipe (cable client gone; seen: camera launcher socket at exit -> exit
     * 141 before the flash fini/fdatasync ran) must return EPIPE, not kill the runner */
    signal(SIGPIPE, SIG_IGN);
    u.txdone = htimer_new("cable-tx", txdone, NULL);
    cable_reset();
    const char *e = getenv("EL71_CABLE");
    u.trace = getenv("EL71_CABLE_TRACE") ? atoi(getenv("EL71_CABLE_TRACE")) : 0;
    const char *rt = getenv("EL71_CABLE_RATE");
    u.rate = rt ? (unsigned)strtoul(rt, NULL, 0) : 46000;
    if (u.rate < 1000) u.rate = 1000;
    const char *pl = getenv("EL71_CABLE_PLUG");
    u.plug_off = pl && (!strcmp(pl, "off") || !strcmp(pl, "0"));
    if (!e || !*e || !strcmp(e, "0")) return 0;
    if (u.plug_off) LOGI("cable", "EL71_CABLE_PLUG=%s: the cable is never shown as plugged (vibra stays usable)", pl);
    static struct sockaddr_in sa;
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    const char *colon = strrchr(e, ':');
    if (colon) {
        char h[64];
        size_t n = (size_t)(colon - e) < sizeof h - 1 ? (size_t)(colon - e) : sizeof h - 1;
        memcpy(h, e, n); h[n] = 0;
        if (inet_pton(AF_INET, h, &sa.sin_addr) != 1) { LOGE("cable", "bad EL71_CABLE host %s", h); return 0; }
        e = colon + 1;
    }
    sa.sin_port = htons((uint16_t)atoi(e));
    if (pipe2(u.wake, O_NONBLOCK | O_CLOEXEC)) { LOGE("cable", "pipe: %s", strerror(errno)); return 0; }
    u.enabled = 1;
    u.tick = htimer_new("cable", tick, NULL);
    htimer_periodic(u.tick, 1000000);
    if (ipc_spawn("cable", cable_thread, &sa)) { LOGE("cable", "cannot start thread"); u.enabled = 0; }
    return 0;
}

static void cable_fini(void)
{
    if (u.nline) { u.line[u.nline] = 0; LOGD("uart0", "%s", u.line); u.nline = 0; }
    LOGI("cable", "usart0: %llu bytes transmitted, %llu received, %llu connections, %llu tx dropped, %llu rx dropped "
         "by the autobaud detector", (unsigned long long)u.tx_bytes, (unsigned long long)u.rx_bytes,
         (unsigned long long)u.n_conn, (unsigned long long)u.tx_drop, (unsigned long long)u.ab_dropped);
}

EL71_DEVICE(cable, .init = cable_init, .reset = cable_reset, .fini = cable_fini, .prio = 26);
