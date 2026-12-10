/* dev/rsvc_pad.c — runner services 0x600: gamepad state for ELFs (rsvc_proto.h; the pad itself: dev/btpad.c).
 * Thread F (HLE stub).  STATE copies a snapshot taken under btpad's lock; KEYS switches the pad's EL71 key mapping
 * off while an ELF reads the pad raw (auto-on 3 s after its last STATE call). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "btpad.h"
#include "rsvc.h"
#include "log.h"

_Static_assert(sizeof(rsvc_pad_t) == 52, "rsvc_pad_t layout");

bool rsvc_pad_available(void) { return btpad_enabled(); }

/* mode (RSVC_PAD_MODE): direct / key emulation, persisted in $EL71N_DIR/pad.mode ("direct" / "keys") */
static int pad_mode = -1;

static const char *mode_path(char *b, size_t n)
{
    const char *d = getenv("EL71N_DIR");
    if (!d || !*d) return NULL;
    snprintf(b, n, "%s/pad.mode", d);
    return b;
}

int rsvc_pad_mode(void)
{
    if (pad_mode < 0) {
        char p[256], t[16] = "";
        pad_mode = RSVC_PADM_DIRECT;
        FILE *f = mode_path(p, sizeof p) ? fopen(p, "r") : NULL;
        if (f) {
            if (fgets(t, sizeof t, f) && !strncmp(t, "keys", 4)) pad_mode = RSVC_PADM_KEYS;
            fclose(f);
        }
        if (pad_mode == RSVC_PADM_KEYS) LOGI("pad", "mode: key emulation (pad.mode)");
    }
    return pad_mode;
}

static void set_mode(int m)
{
    char p[256];
    pad_mode = m;
    if (m == RSVC_PADM_KEYS) btpad_keys_enable(true);       /* a game may have switched them off */
    LOGI("pad", "mode: %s", m == RSVC_PADM_KEYS ? "key emulation" : "direct");
    if (!mode_path(p, sizeof p)) return;
    FILE *f = fopen(p, "w");
    if (!f) { LOGW("pad", "%s: cannot write", p); return; }
    fputs(m == RSVC_PADM_KEYS ? "keys\n" : "direct\n", f);
    fclose(f);
}

int32_t rsvc_pad_call(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3)
{
    (void)a2; (void)a3;
    if (!btpad_enabled()) return -RSVC_ENOSYS;
    switch (op) {
    case RSVC_PAD_MODE:
        if (a1 == RSVC_PADM_DIRECT || a1 == RSVC_PADM_KEYS) { if ((int)a1 != rsvc_pad_mode()) set_mode((int)a1); }
        else if (a1 != RSVC_PADM_QUERY) return -RSVC_EINVAL;
        return rsvc_pad_mode();
    case RSVC_PAD_STATE: {
        if (!rsvc_rd(a1, 4)) return -RSVC_EFAULT;
        uint32_t size = *(volatile uint32_t *)(uintptr_t)a1;
        if (size > sizeof(rsvc_pad_t)) size = sizeof(rsvc_pad_t);
        if (size < 8 || !rsvc_wr(a1, size)) return -RSVC_EFAULT;
        btpad_snapshot_t s;
        btpad_snapshot(&s);
        btpad_keys_touch();
        rsvc_pad_t v;
        memset(&v, 0, sizeof v);
        v.size = sizeof v;
        v.state = (uint32_t)s.state;
        v.seq = s.seq;
        v.buttons = s.s.buttons;
        v.lx = s.s.lx; v.ly = s.s.ly; v.rx = s.s.rx; v.ry = s.s.ry;
        v.lt = s.s.lt; v.rt = s.s.rt;
        v.hat = s.s.hat;
        v.battery = (int8_t)(s.battery < 0 || s.battery > 100 ? -1 : s.battery);
        v.keys = s.keys;
        if (rsvc_pad_mode() == RSVC_PADM_KEYS) {   /* key emulation: the game gets no pad (uses the keys) */
            v.state = RSVC_PAD_ST_OFF;
            v.buttons = 0;
            v.lx = v.ly = v.rx = v.ry = 0;
            v.lt = v.rt = 0;
            v.hat = 0;
            v.keys = 1;
        } else if (rsvc_ovl_grabbed()) {       /* the overlay is open: the game sees an idle pad (state, battery stay) */
            v.buttons = 0;
            v.lx = v.ly = v.rx = v.ry = 0;
            v.lt = v.rt = 0;
            v.hat = 0;
        }
        v.age_ms = s.age_ms;
        memcpy((void *)(uintptr_t)a1, &v, size);
        return (int32_t)v.state;
    }
    case RSVC_PAD_KEYS:
        if (rsvc_pad_mode() == RSVC_PADM_KEYS) return 0;    /* key emulation: the keys stay on */
        btpad_keys_enable(a1 != 0);
        return 0;
    }
    return -RSVC_ENOSYS;
}
