/* dev/keypad.c — KEYPAD scanner F4D00000 (IRQ 108 INT0 = press, 111 INT3 = release).  M1-T9.
 * Port of pmb887x-emu keypad.c (GPL-2.0), research/C-peripherals.md §5:
 *   PORT0..2 (+18/+1C/+20): 3 ports x 4 OUT bytes x 8 IN bits, active low (pressed = 0); port = OUT/4, byte = OUT%4.
 *   A key = matrix point KEYM(a,b) = toml [a, b] = IN a, OUT b, or KEY_ROW(a) = [a, 0..8] (END_CALL, CAMERA, PTT,
 *   VOL_UP, VOL_DOWN: input a on every output 0..8).  Points are reference-counted, so overlapping keys
 *   (SEND [0,6] and END_CALL [0,0..8]) release correctly.
 *   Every press/release of a point sets SRR of INT0 (press) / INT3 (release); the firmware ISR (A0518044 /
 *   A0517F30) clears SRE, copies PORT0..2 to A8E0A940+8.. and wakes its HISR, then sets CLRR.
 * Input comes through input.h: key_event() from any thread is queued; this model drains the queue on thread F
 * from a 10 ms host timer (input_poll), started by keypad_poll_start() when a frontend exists.  INT1/INT2 (auto repeat) are kept as
 * plain SRC registers: the firmware disables them and does repeat in software. */
#include <string.h>
#include "dev.h"
#include "log.h"
#include "timers.h"
#include "input.h"
#include "pmb_mod.h"

#define KP_PORTS  3
#define KP_OUTS   (4 * KP_PORTS)
#define KP_INS    8
#define KP_POLL_NS      10000000ull    /* 10 ms drain (GSM on, or EL71_PWR_LEAN=0: as before) */
#define KP_POLL_LEAN_NS 250000000ull   /* power: safety drain only; input.c's push() posts the poll at once */
bool pm_lean_ticks(void);


static struct {
    pmod_src_t src[4];
    uint32_t con;
    uint32_t port[KP_PORTS];
    uint8_t state[KP_OUTS][KP_INS];
    htimer_t *poll;
    uint64_t presses, releases;
} kp;

static void point(int out, int in, int down)
{
    if (out < 0 || out >= KP_OUTS || in < 0 || in >= KP_INS) return;
    uint8_t *s = &kp.state[out][in];
    if (down) (*s)++;
    else if (*s) (*s)--;
    uint32_t mask = (1u << in) << ((out % 4) * 8);
    if (*s) kp.port[out / 4] &= ~mask;
    else kp.port[out / 4] |= mask;
}

/* host time of the last key event delivered to the matrix (poweroff.c: a panel power-down long after the last
 * key, or without any key since boot, is the display power saving, not EL71's switch-off) */
volatile uint64_t keypad_last_event_ns;

/* key sink (thread F, from input_poll) */
static void kp_key(int code, int down)
{
    if (code < 0) return;
    keypad_last_event_ns = host_now_ns();
    /* toml pair [a, b] = KEYM(a, b): a = KP_IN bit, b = KP_OUT (pmb887x-emu board/keyboard.c keymap_init:
     * first element -> bit kp_in, the rest -> outputs; the "[KP_OUTx, KP_INx]" comment in the toml and the
     * out/in names in input.h are swapped).  Verified on the image: KEYM(2,3) read as '9' = [3,2] when taken
     * as (out=2,in=3).  KEY_ROW(a) = [a, 0..8]: input a shorted to every output 0..8. */
    if (KEY_IS_ROW(code)) {
        for (int out = 0; out <= 8; out++) point(out, code & 0xF, down);
    } else point(KEY_IN(code), KEY_OUT(code), down);
    if (down) { kp.presses++; pmod_src_trigger(&kp.src[0]); }
    else { kp.releases++; pmod_src_trigger(&kp.src[3]); }
    LOGD("keypad", "key %03x %s: PORT %08x %08x %08x", code, down ? "down" : "up", kp.port[0], kp.port[1], kp.port[2]);
}

static uint64_t kp_period;
static void kp_rate(void)
{
    uint64_t p = pm_lean_ticks() ? KP_POLL_LEAN_NS : KP_POLL_NS;
    if (p != kp_period) { kp_period = p; htimer_periodic(kp.poll, p); }
}

static void kp_poll(void *opaque) { (void)opaque; input_poll(); kp_rate(); }

/* strong override of input.c's weak hook: any thread queued a key/switch event -> drain it on thread F now */
void input_wake(void)
{
    if (kp.poll && htimer_active(kp.poll) && kp_period == KP_POLL_LEAN_NS) htimer_post(kp.poll);
}

/* Start draining the input queue every 10 ms.  Called by frontends that produce keys (ipc_init for --ipc/--scn,
 * later the evdev backend), so runs without input do not get an extra 100 wakeups/s. */
void keypad_poll_start(void)
{
    if (kp.poll && !htimer_active(kp.poll)) kp_rate();
}

static uint32_t kp_read(void *opaque, uint32_t off, unsigned size)
{
    uint32_t v;
    switch (off & ~3u) {
    case KEYPAD_ID:    v = 0xF046C021u; break;
    case KEYPAD_CON:   v = kp.con; break;
    case KEYPAD_ISR: {
        v = 0;
        for (int i = 0; i < KP_PORTS; i++) if (kp.port[i] != 0xFFFFFFFFu) v |= KEYPAD_ISR_KEY_PRESSED;
        break;
    }
    case KEYPAD_PORT0: case KEYPAD_PORT1: case KEYPAD_PORT2:
        v = kp.port[((off & ~3u) - KEYPAD_PORT0) / 4]; break;
    case KEYPAD_INT0_SRC: case KEYPAD_INT1_SRC: case KEYPAD_INT2_SRC: case KEYPAD_INT3_SRC:
        v = pmod_src_get(&kp.src[((off & ~3u) - KEYPAD_INT0_SRC) / 4]); break;
    default:
        if (log_once(0x4B500000000ull | off)) LOGW("keypad", "read of unknown register +%03x", off);
        v = 0;
    }
    return pmod_rd_sub(v, off, size);
}

static void kp_write(void *opaque, uint32_t off, uint32_t val, unsigned size)
{
    switch (off & ~3u) {
    case KEYPAD_CON:
        kp.con = pmod_wr_sub(kp.con, off, val, size) & (KEYPAD_CON_NEXT_REPEAT_DELAY | KEYPAD_CON_FIRST_REPEAT_DELAY);
        break;
    case KEYPAD_INT0_SRC: case KEYPAD_INT1_SRC: case KEYPAD_INT2_SRC: case KEYPAD_INT3_SRC: {
        pmod_src_t *s = &kp.src[((off & ~3u) - KEYPAD_INT0_SRC) / 4];
        pmod_src_set(s, pmod_wr_sub(pmod_src_get(s), off, val, size));
        break;
    }
    default:
        if (log_once(0x4B510000000ull | off)) LOGW("keypad", "write of unknown register +%03x = %08x", off, val);
    }
}

static const mmio_ops_t kp_ops = { kp_read, kp_write };

static void kp_reset(void)
{
    kp.con = 0;
    memset(kp.state, 0, sizeof kp.state);
    for (int i = 0; i < KP_PORTS; i++) kp.port[i] = 0xFFFFFFFFu;
    for (int i = 0; i < 4; i++) pmod_src_reset(&kp.src[i]);
}

static int kp_init(void)
{
    for (int i = 0; i < 4; i++) pmod_src_init(&kp.src[i], 108 + i);
    kp_reset();
    if (mmio_map(0xF4D00000u, KEYPAD_IO_SIZE, &kp_ops, &kp, "keypad")) return -1;
    input_set_sink(kp_key);
    kp.poll = htimer_new("keypad-input", kp_poll, NULL);
    return 0;
}

static void kp_fini(void)
{
    if (kp.presses || kp.releases)
        LOGI("keypad", "%llu presses, %llu releases delivered", (unsigned long long)kp.presses, (unsigned long long)kp.releases);
}

EL71_DEVICE(keypad, .init = kp_init, .reset = kp_reset, .fini = kp_fini, .prio = 50);

/* test hooks (tests/test_ipc.c): current PORTn; re-attach as the key sink (other tests install their own) */
void keypad_attach(void) { input_set_sink(kp_key); }
void keypad_poll_stop(void) { if (kp.poll) htimer_stop(kp.poll); }
uint32_t keypad_port(int n) { return n >= 0 && n < KP_PORTS ? kp.port[n] : 0; }
