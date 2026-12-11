/* el71ovl — game overlay daemon for the el71-native runner on the Nokia 2780 (runner services 0x700, rsvc_proto.h).
 *
 * Install: 4:\ZBin\Daemons\el71ovl_ELKA.elf (ElfPack starts it at boot).  Optional 4:\ZBin\etc\el71ovl.ini:
 *     rec_limit = 600        recording time limit, s (runner max 3600)
 *     close_after_shot = 0   1: the overlay closes after a screenshot
 *     log = 0                1: log to 4:\el71ovl.log (tests)
 * The Xbox button of the gamepad (or the Nokia's Menu key) opens a full-screen overlay over whatever runs (firmware
 * menus, Java, ELF games; the runner counts the presses and freezes the frame of the press, so it works even while
 * a game holds the screen through direct present or reads the pad raw).  The overlay shows the frozen frame
 * darkened, a header (clock, Nokia battery, free space where the files go), the pad / fps line, the menu, free RAM
 * (Nokia / EL71), a status line and the soft-key labels.  Menu: Screenshot, Record video / Stop, Volume < >,
 * Brightness < > (the EL71's own display brightness setting), Pad mode, Pair gamepad (< > = forget the pad), Idle
 * screen, Close app.  Screenshots and videos go straight onto the memory card (4:\Pictures, 4:\Videos; the runner
 * writes them, 4:\ being Linux files), else onto the Nokia (moved to the microSD after EL71 exits).
 * Keys: up / down = choose (the list scrolls), OK / pad A / left soft = do, left / right = change the value of the
 * row, VOL+ / VOL- = volume anywhere, right soft / pad B / red / the Xbox button again = close.  While open, the
 * pad's keys go to the overlay and games see an idle pad (rsvc GRAB).
 * The daemon has no CSM of its own: a GBS timer polls RSVC_OVL_POLL every ~100 ms; the overlay is a CSM + GUI made
 * on demand.  The timer must run in the MMI process: ElfPack may start daemons in the HELPER process, and an ELF game
 * that runs its game loop there (SUBPROC: OpenLara, Tux Racer, Duke3D) keeps HELPER busy for the whole game, so a
 * HELPER timer never fired while the game ran (seen with OpenLara, 2026-12-10: no poll for the whole game, the
 * overlay could not open).  main() started outside MMI makes a short-lived CSM; its first message (in MMI) moves the
 * timer to MMI and closes that CSM.  The runner entry (swilib 0x3F9) is probed before each use until it is there (it
 * appears a while after ElfPack starts the daemons).  On a real EL71 / an older runner it just keeps probing quietly
 * (a timer, no UI). */
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <swilib.h>
#include "rsvc_proto.h"

extern const int __sys_switab_addres[] __attribute__((weak));
static rsvc_fn rs;
static uint32_t feats;
#define R(op, a, b, c) rs((op), (uint32_t)(a), (uint32_t)(b), (uint32_t)(c))

#define W 240
#define H 320
#define POLL_TICKS 22                   /* ~100 ms (1 tick = 4.615 ms) */
#define PAIR_SECS  60
#define BRIGHT_STEP 10                  /* % per left / right press (SaveMaxIllumination takes 0..100) */

/* ---- settings ---- */
static int cfg_rec_limit = 600, cfg_close_after_shot, cfg_log;

/* log = 1 in the ini: 4:\el71ovl.log (tests) */
static void L(const char *fmt, ...)
{
    if (!cfg_log) return;
    char b[160];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b, sizeof b - 2, fmt, ap);
    va_end(ap);
    if (n > (int)sizeof b - 3) n = sizeof b - 3;
    b[n++] = '\r'; b[n++] = '\n';
    unsigned err;
    int fd = sys_open("4:\\el71ovl.log", A_WriteOnly | A_Create | A_Append | A_BIN, P_READ | P_WRITE, &err);
    if (fd >= 0) { sys_write(fd, b, n, &err); sys_close(fd, &err); }
}

static void load_ini(void)
{
    unsigned err;
    int fd = sys_open("4:\\ZBin\\etc\\el71ovl.ini", A_ReadOnly | A_BIN, P_READ, &err);
    if (fd < 0) return;
    char b[512];
    int n = sys_read(fd, b, sizeof b - 1, &err);
    sys_close(fd, &err);
    if (n <= 0) return;
    b[n] = 0;
    for (char *l = b; l && *l;) {
        char *e = strpbrk(l, "\r\n");
        if (e) *e++ = 0;
        char k[32];
        int v;
        if (*l != '#' && *l != ';' && sscanf(l, " %31[a-z_] = %d", k, &v) == 2) {
            if (!strcmp(k, "rec_limit")) cfg_rec_limit = v;
            else if (!strcmp(k, "close_after_shot")) cfg_close_after_shot = v;
            else if (!strcmp(k, "log")) cfg_log = v;
        }
        l = e;
    }
}

/* ---- runner entry: probed before use (not in main(): the entry appears with a delay) ---- */
static int probe(void)
{
    if (rs) return 1;
    uint32_t e = __sys_switab_addres ? (uint32_t)__sys_switab_addres[RSVC_SWI] : 0;
    if (e - RSVC_SLOT_LO >= RSVC_SLOT_HI - RSVC_SLOT_LO) return 0;
    rsvc_fn f = (rsvc_fn)e;
    rsvc_info_t inf;
    memset(&inf, 0, sizeof inf);
    inf.size = sizeof inf;
    if (f(RSVC_PROBE, (uint32_t)&inf, 0, 0) < 1 || !(inf.features & RSVC_F_OVL)) return 0;
    feats = inf.features;
    rs = f;
    return 1;
}

/* ---- overlay state ---- */
typedef struct { CSM_RAM csm; int gui_id; } OVL_CSM;
static int ovl_csm_id, gui_id, below_id, focused;
static uint16_t *bg;                    /* the frozen frame, darkened (RGB565 240x320) */
static IMGHDR bg_img;
static WSHDR *ws;
static rsvc_ovl_info_t info;
static int info_new;                    /* the runner fills the 2026-12-11 fields (files_to, battery, pairing) */
static char status[64];
static unsigned ticks;                  /* poll timer ticks (~100 ms) */
static unsigned status_at;              /* ticks when set: shown for ~6 s in the info line, then pad / fps again */
static int status_bad;                  /* status line in red (a failure) */
static int sel, top, confirm_kill, confirm_forget;
static uint32_t open_count;
static int rec_watch;                   /* we started a recording: report its end (card full, time limit) */

enum { M_SHOT, M_REC, M_VOL, M_BRIGHT, M_PAD, M_PAIR, M_IDLE, M_KILL, M_ALL };
static int items[M_ALL], n_items;

static const char c_white[4] = { 0xFF, 0xFF, 0xFF, 0x64 }, c_grey[4] = { 0xB0, 0xB0, 0xB0, 0x64 },
                  c_panel[4] = { 0x10, 0x18, 0x28, 0x64 }, c_sel[4] = { 0x20, 0x60, 0xC0, 0x64 },
                  c_line[4] = { 0x50, 0x70, 0xA0, 0x64 }, c_red[4] = { 0xFF, 0x30, 0x30, 0x64 },
                  c_green[4] = { 0x60, 0xE0, 0x60, 0x64 }, c_yellow[4] = { 0xFF, 0xD0, 0x40, 0x64 },
                  c_none[4] = { 0, 0, 0, 0 };

static int text_w(const char *s, int font)
{
    wsprintf(ws, "%t", s);
    return Get_WS_width(ws, font);
}

/* one line in [x1, x2]: cut with ".." when it does not fit (nothing ever runs past the box) */
static void text(const char *s, int x1, int y1, int x2, int y2, int font, int align, const char *pen)
{
    char b[80];
    snprintf(b, sizeof b, "%s", s);
    int n = (int)strlen(b);
    if (text_w(b, font) > x2 - x1) {
        while (n > 1) {
            b[--n] = 0;
            char t[84];
            snprintf(t, sizeof t, "%s..", b);
            if (text_w(t, font) <= x2 - x1) break;
        }
        strcat(b, "..");
        wsprintf(ws, "%t", b);
    }
    DrawString(ws, x1, y1, x2, y2, font, align, pen, c_none);
}

/* dst = the first of the texts (NULL-terminated list) that fits WIDTH */
static void fit(char *dst, int dsz, int width, const char *const *t)
{
    for (int i = 0; t[i]; i++) {
        snprintf(dst, dsz, "%s", t[i]);
        if (!ws || text_w(dst, FONT_SMALL) <= width) return;
    }
}
#define FIT(dst, w, ...) do { const char *const t_[] = { __VA_ARGS__, NULL }; fit(dst, sizeof dst, w, t_); } while (0)

/* ---- the EL71's own display brightness: Settings > Display > Illumination (setup DISPLAY_ILLUMINATION, 0..100 %).
 * EL71 sw45 (checked under qemu, 2026-12-11): RamScreenBrightness() = A8E6A170, byte 0 = that setting (byte 1 the
 * level in use, byte 3 the backlight duration in s; swilib's LIGHT_PARAM names do not fit this model).
 * SaveMaxIllumination(v) sets bytes 0/1 (the Display menu then shows v %); SetIllumination(display, v) lights the
 * screen with it now: PMIC PWM1 = v * 80 / 100, which the runner maps linearly to the Nokia backlight. ---- */
static int bright_get(void)
{
    const unsigned char *p = (const unsigned char *)RamScreenBrightness();
    return p && p[0] <= 100 ? p[0] : -1;
}

static void bright_step(int d)
{
    int v = bright_get();
    if (v < 0) return;
    v = (v + BRIGHT_STEP / 2) / BRIGHT_STEP * BRIGHT_STEP + d * BRIGHT_STEP;
    if (v < BRIGHT_STEP) v = BRIGHT_STEP;   /* never fully dark from here */
    if (v > 100) v = 100;
    SaveMaxIllumination(v);                 /* the setting (what the firmware's menu shows) */
    SetIllumination(ILLUMINATION_DEV_DISPLAY, 1, v, 0);   /* and the light now */
    L("brightness %d (setting now %d)", v, bright_get());
}

static int32_t pad_mode = -1;     /* RSVC_PAD_MODE: 0 direct, 1 key emulation, < 0 not offered */
static void refresh_info(void)
{
    memset(&info, 0, sizeof info);
    info.size = sizeof info;
    if (rs) R(RSVC_OVL_INFO, &info, 0, 0);
    info_new = info.size >= sizeof info;
    if (!info_new) info.battery = -1;
    pad_mode = rs && (feats & RSVC_F_PADMODE) ? R(RSVC_PAD_MODE, RSVC_PADM_QUERY, 0, 0) : -1;
    /* the menu: only what this runner can do */
    int cur = n_items ? items[sel] : M_SHOT;
    n_items = 0;
    items[n_items++] = M_SHOT;
    items[n_items++] = M_REC;
    items[n_items++] = M_VOL;
    if (bright_get() >= 0) items[n_items++] = M_BRIGHT;
    if (pad_mode >= 0) items[n_items++] = M_PAD;
    if ((feats & RSVC_F_PAD) && info_new) items[n_items++] = M_PAIR;
    items[n_items++] = M_IDLE;
    items[n_items++] = M_KILL;
    sel = 0;
    for (int i = 0; i < n_items; i++) if (items[i] == cur) sel = i;
}

/* the firmware's own heap: its GetFreeRamAvail (EL71 sw45 A0092F9B, Thumb).  Called directly: with the runner's
 * extra heap on, the library entry 0x5F an ELF reaches returns the extra heap's free space instead */
static uint32_t fw_heap_free(void)
{
    if (!rs) return (uint32_t)GetFreeRamAvail();
    return (uint32_t)((int (*)(void))0xA0092F9Bu)();
}

/* 312 MB / 4.4 MB / 820 KB / 15 GB */
static void size_txt(char *b, int n, uint32_t kb)
{
    if (kb < 1024) snprintf(b, n, "%u KB", (unsigned)kb);
    else if (kb < 10240) snprintf(b, n, "%u.%u MB", (unsigned)(kb >> 10), (unsigned)((kb & 1023) * 10 >> 10));
    else if (kb < 10u << 20) snprintf(b, n, "%u MB", (unsigned)(kb >> 10));
    else snprintf(b, n, "%u GB", (unsigned)(kb >> 20));
}

static const char *item_text(int it, char *b, int n)
{
    switch (it) {
    case M_SHOT: return "Screenshot";
    case M_REC:
        if (info.rec) snprintf(b, n, "Stop recording %u:%02u", (unsigned)(info.rec_ms / 60000), (unsigned)(info.rec_ms / 1000 % 60));
        else snprintf(b, n, "Record video");
        return b;
    case M_VOL:
        if (info.volume_db <= -99) snprintf(b, n, "Volume: mute");
        else snprintf(b, n, "Volume: %d dB", (int)info.volume_db);
        return b;
    case M_BRIGHT:
        snprintf(b, n, "Brightness: %d%%", bright_get());
        return b;
    case M_PAD:
        return pad_mode == RSVC_PADM_KEYS ? "Pad mode: keys only" : "Pad mode: games";
    case M_PAIR:
        if (confirm_forget) return "Forget the pad? OK";
        if (info.pad_pair_s) { snprintf(b, n, "Pairing... %u s", (unsigned)info.pad_pair_s); return b; }
        return "Pair gamepad";
    case M_IDLE: return "Idle screen";
    case M_KILL: return confirm_kill ? "Close app? OK" : "Close app";
    }
    return "";
}

static int has_lr(int it) { return it == M_VOL || it == M_BRIGHT || (it == M_PAIR && info.pad_bonded && !info.pad_pair_s); }

/* a small "<  >" hint at the right end of a row with a value (lines: always fits) */
static void lr_arrows(int xr, int y, int h, const char *pen)
{
    int cy = y + h / 2, a = h / 4 < 3 ? 3 : h / 4;
    for (int k = 0; k < 2; k++) {
        int xl = xr - 22 + k, xrr = xr - 2 - k;
        DrawLine(xl, cy, xl + a, cy - a, 0, pen); DrawLine(xl, cy, xl + a, cy + a, 0, pen);
        DrawLine(xrr, cy, xrr - a, cy - a, 0, pen); DrawLine(xrr, cy, xrr - a, cy + a, 0, pen);
    }
}

static void gui_onredraw(GUI *data)
{
    (void)data;
    if (bg) DrawIMGHDR(0, 0, &bg_img);
    else DrawRectangle(0, 0, W - 1, H - 1, 0, c_panel, c_panel);
    int fs = FONT_SMALL, fh = GetFontYSIZE(fs);
    if (fh < 10 || fh > 40) fh = 18;
    char b[64], b2[24], b3[24];
    /* ---- header: clock | battery, where the files go and its free space ---- */
    DrawRectangle(0, 0, W - 1, fh + 3, 0, c_panel, c_panel);
    TDate d;
    TTime t;
    GetDateTime(&d, &t);
    snprintf(b, sizeof b, "%02u:%02u", t.hour, t.min);
    int cw = text_w(b, fs) + 2;
    text(b, 4, 2, 4 + cw, fh + 2, fs, TEXT_ALIGNLEFT, c_white);
    {
        const char *where = info_new && info.files_to == RSVC_FILES_CARD ? "Card" : "Nokia";
        size_txt(b3, sizeof b3, info.disk_free_mb << 10);
        b2[0] = 0;
        if (info.battery >= 0) snprintf(b2, sizeof b2, "%d%%%s", (int)info.battery, info.charging ? "+" : "");
        char x1[48], x2[48], x3[48];
        snprintf(x1, sizeof x1, "%s%s%s %s", b2[0] ? "Bat " : "", b2, b2[0] ? "  " : "", where);
        snprintf(x1 + strlen(x1), sizeof x1 - strlen(x1), " %s", b3);
        snprintf(x2, sizeof x2, "%s%s%s %s", b2, b2[0] ? " " : "", where, b3);
        snprintf(x3, sizeof x3, "%s%s%s", b2, b2[0] ? " " : "", b3);
        int x0 = 4 + cw + 8;
        FIT(b, W - 5 - x0, x1, x2, x3);
        text(b, x0, 2, W - 5, fh + 2, fs, TEXT_ALIGNRIGHT,
             info.disk_free_mb < 50 || (info.battery >= 0 && info.battery <= 10 && !info.charging) ? c_red : c_grey);
    }
    int y = fh + 4;
    /* ---- info line: the last action's result (~6 s), else pad + fps before the press ---- */
    DrawRectangle(0, y, W - 1, y + fh + 2, 0, c_panel, c_panel);
    const char *pen = c_white;
    if (status[0] && ticks - status_at < 60) { snprintf(b, sizeof b, "%s", status); pen = status_bad ? c_red : c_green; }
    else if (info.pad_pair_s) { snprintf(b, sizeof b, "Pad: pairing, %us left", (unsigned)info.pad_pair_s); pen = c_yellow; }
    else {
        if (info.pad_state == RSVC_PAD_ST_READY && info.pad_battery >= 0) snprintf(b, sizeof b, "Pad %d%%", (int)info.pad_battery);
        else snprintf(b, sizeof b, "Pad %s", info.pad_state == RSVC_PAD_ST_READY ? "on" : info.pad_state ? "off" : "-");
        snprintf(b2, sizeof b2, "   %u.%u fps", (unsigned)(info.fps_x10 / 10), (unsigned)(info.fps_x10 % 10));
        strcat(b, b2);
    }
    text(b, 6, y + 1, W - 6, y + fh + 1, fs, TEXT_ALIGNLEFT, pen);
    y += fh + 5;
    /* ---- bottom up: soft keys, then RAM ---- */
    int y_soft = H - fh - 3, y_ram = y_soft - 3 * fh - 3;
    DrawRectangle(0, y_soft, W - 1, H - 1, 0, c_line, c_line);
    int it = n_items ? items[sel] : M_SHOT;
    text(it == M_PAIR && info.pad_pair_s && !confirm_forget ? "Stop" : "Select", 4, y_soft + 2, W / 2, H - 1, fs,
         TEXT_ALIGNLEFT, c_white);
    text("Back", W / 2, y_soft + 2, W - 5, H - 1, fs, TEXT_ALIGNRIGHT, c_white);
    DrawRectangle(0, y_ram - 2, W - 1, y_soft - 1, 0, c_panel, c_panel);
    text("RAM", 6, y_ram, W - 6, y_ram + fh, fs, TEXT_ALIGNLEFT, c_grey);
    int lw = text_w("SIEMENS:", fs), xv = 20 + lw + 8;
    size_txt(b2, sizeof b2, info.host_mem_kb);
    text("NOKIA:", 20, y_ram + fh, xv - 2, y_ram + 2 * fh, fs, TEXT_ALIGNLEFT, c_white);
    text(info.host_mem_kb ? b2 : "-", xv, y_ram + fh, W - 6, y_ram + 2 * fh, fs, TEXT_ALIGNLEFT, c_white);
    /* EL71: the runner's extra ELF heap (what GetFreeRamAvail gives ELFs, SieHelper's figure); the firmware's own
     * heap beside the "RAM" label */
    uint32_t heap_kb = fw_heap_free() >> 10;
    if (info_new && info.ext_size_kb) {
        size_txt(b3, sizeof b3, heap_kb);
        snprintf(b, sizeof b, "heap %s", b3);
        text(b, 60, y_ram, W - 6, y_ram + fh, fs, TEXT_ALIGNRIGHT, c_grey);
        size_txt(b2, sizeof b2, info.ext_free_kb);
    } else size_txt(b2, sizeof b2, heap_kb);
    text("SIEMENS:", 20, y_ram + 2 * fh, xv - 2, y_ram + 3 * fh, fs, TEXT_ALIGNLEFT, c_white);
    text(b2, xv, y_ram + 2 * fh, W - 6, y_ram + 3 * fh, fs, TEXT_ALIGNLEFT, c_white);
    /* ---- the menu between: scrolls so the selection is always in view ---- */
    int ih = fh + 3, y_end = y_ram - 4;
    int vis = (y_end - y) / ih;
    if (vis < 1) vis = 1;
    if (vis > n_items) vis = n_items;
    if (sel < top) top = sel;
    if (sel >= top + vis) top = sel - vis + 1;
    if (top > n_items - vis) top = n_items - vis;
    if (top < 0) top = 0;
    int sb = n_items > vis;             /* scroll bar on the right */
    int xr = sb ? W - 11 : W - 5, y0 = y;
    for (int i = top; i < top + vis; i++) {
        int y2 = y + ih - 2, me = items[i];
        DrawRectangle(4, y, xr, y2, 0, i == sel ? c_sel : c_panel, i == sel ? c_sel : c_panel);
        const char *s = item_text(me, b, sizeof b);
        int lr = i == sel && has_lr(me);
        if (lr) lr_arrows(xr - 3, y, ih - 2, c_white);
        text(s, 10, y + 1, lr ? xr - 28 : xr - 3, y2, fs, TEXT_ALIGNLEFT,
             (me == M_REC && info.rec) ? c_red : (me == M_PAIR && (info.pad_pair_s || confirm_forget)) ? c_yellow
             : (me == M_KILL && confirm_kill) ? c_yellow : c_white);
        y += ih;
    }
    if (sb) {
        int h = vis * ih - 2;
        int th = h * vis / n_items, ty = y0 + h * top / n_items;
        if (th < 8) th = 8;
        DrawRectangle(W - 8, y0, W - 5, y0 + h, 0, c_panel, c_panel);
        DrawRectangle(W - 8, ty, W - 5, ty + th, 0, c_line, c_line);
    }
}

static void gui_oncreate(GUI *data, malloc_func_t m) { (void)m; data->state = CSM_GUI_STATE_UNFOCUSED; }
static void gui_onclose(GUI *data, mfree_func_t f) { (void)f; data->state = CSM_GUI_STATE_CLOSED; focused = 0; }
static void gui_onfocus(GUI *data, malloc_func_t m, mfree_func_t f)
{
    (void)m; (void)f;
    DisableIDLETMR();
    DisableIconBar(1);
    data->state = CSM_GUI_STATE_FOCUSED;
    focused = 1;
}
static void gui_onunfocus(GUI *data, mfree_func_t f)
{
    (void)f;
    if (data->state != CSM_GUI_STATE_FOCUSED) return;
    focused = 0;
    DisableIconBar(0);
    data->state = CSM_GUI_STATE_UNFOCUSED;
}

/* ---- actions ---- */
static GBSTMR act_tmr;
static int pending_act;                 /* after the overlay closed: start recording / red key / close app */
enum { PA_NONE, PA_REC, PA_IDLE, PA_KILL };

static void close_overlay(void)
{
    if (ovl_csm_id) CloseCSM(ovl_csm_id);
}

static const char *space_word(void) { return info_new && info.files_to == RSVC_FILES_CARD ? "card full" : "no space"; }

static void act_proc(GBSTMR *t)
{
    (void)t;
    int a = pending_act;
    pending_act = PA_NONE;
    if (a == PA_REC && rs) {
        int32_t r = R(RSVC_OVL_REC, 1, cfg_rec_limit, 0);
        if (r < 0) {
            char m[64];
            snprintf(m, sizeof m, "Recording failed: %s", r == -RSVC_ENOSPC ? space_word() : r == -RSVC_EALREADY ? "already on" : "error");
            ShowMSG(1, (int)m);
        } else rec_watch = 1;
    } else if (a == PA_IDLE) {
        GBS_SendMessage(MMI_CEPID, KEY_DOWN, RED_BUTTON);
        GBS_SendMessage(MMI_CEPID, KEY_UP, RED_BUTTON);
    } else if (a == PA_KILL) {
        CSMROOT *root = CSM_root();
        if (below_id && below_id != root->idle_id && FindCSMbyID(below_id)) CloseCSM(below_id);
    }
}

/* a file saved: "Saved: 4:\Pictures" / "Saved on the Nokia"; WHAT "Shot" / "Video" */
static void saved_status(const char *what, const rsvc_ovl_file_t *fi, uint32_t mb)
{
    char a[64], b[64], c[64];
    if (fi->dir[0] == '4') {
        snprintf(a, sizeof a, "%s saved: %s", what, fi->dir);
        snprintf(b, sizeof b, "%s: %s", what, fi->dir);
        snprintf(c, sizeof c, "Saved to the card");
    } else {
        snprintf(a, sizeof a, "%s saved on the Nokia (no card)", what);
        snprintf(b, sizeof b, "%s saved on the Nokia", what);
        snprintf(c, sizeof c, "Saved on the Nokia");
    }
    if (mb) {
        char x[64];
        snprintf(x, sizeof x, "%s, %u MB", a, (unsigned)mb);
        FIT(status, W - 8, x, a, b, c);
    } else FIT(status, W - 8, a, b, c);
}

static void do_item(int it)
{
    status[0] = 0;
    status_bad = 0;
    L("item %d", it);
    if (it != M_KILL) confirm_kill = 0;
    rsvc_ovl_file_t fi;
    memset(&fi, 0, sizeof fi);
    fi.size = sizeof fi;
    switch (it) {
    case M_SHOT: {
        int32_t r = R(RSVC_OVL_SHOT, &fi, RSVC_SHOT_FROZEN, 0);
        if (r < 0) {
            status_bad = 1;
            if (r == -RSVC_ENOSPC) snprintf(status, sizeof status, "Screenshot failed: %s", space_word());
            else snprintf(status, sizeof status, "Screenshot failed (%d)", (int)r);
            break;
        }
        L("shot %s\\%s %u bytes", fi.dir, fi.name, (unsigned)fi.bytes);
        saved_status("Shot", &fi, 0);
        if (cfg_close_after_shot) { close_overlay(); return; }
        break;
    }
    case M_REC:
        refresh_info();
        if (info.rec) {
            rec_watch = 0;
            int32_t r = R(RSVC_OVL_REC, 0, 0, &fi);
            if (r < 0) { status_bad = 1; snprintf(status, sizeof status, "Stop failed (%d)", (int)r); }
            else { L("video %s\\%s %u bytes", fi.dir, fi.name, (unsigned)fi.bytes); saved_status("Video", &fi, fi.bytes >> 20); }
        } else {                        /* start once the game is back on the screen */
            pending_act = PA_REC;
            close_overlay();
            return;
        }
        break;
    case M_VOL:
    case M_BRIGHT:
        break;
    case M_PAD:
        if (pad_mode >= 0) {
            int32_t r = R(RSVC_PAD_MODE, pad_mode == RSVC_PADM_KEYS ? RSVC_PADM_DIRECT : RSVC_PADM_KEYS, 0, 0);
            if (r < 0) { status_bad = 1; snprintf(status, sizeof status, "Pad mode failed (%d)", (int)r); }
            else snprintf(status, sizeof status, r == RSVC_PADM_KEYS ? "Pad: EL71 keys only" : "Pad: games may read it");
        }
        break;
    case M_PAIR: {
        int32_t r;
        if (confirm_forget) {
            confirm_forget = 0;
            r = R(RSVC_OVL_PAD_PAIR, RSVC_PAIR_FORGET, 0, 0);
            if (r < 0) { status_bad = 1; snprintf(status, sizeof status, "Forget failed (%d)", (int)r); }
            else snprintf(status, sizeof status, "Pad forgotten");
        } else if (info.pad_pair_s) {
            r = R(RSVC_OVL_PAD_PAIR, 0, 0, 0);
            snprintf(status, sizeof status, "Pairing stopped");
        } else {
            r = R(RSVC_OVL_PAD_PAIR, PAIR_SECS, 0, 0);
            if (r == -RSVC_ENOSYS) { status_bad = 1; snprintf(status, sizeof status, "Needs a newer el71run"); }
            else if (r < 0) { status_bad = 1; snprintf(status, sizeof status, "No gamepad support (Bluetooth?)"); }
            else FIT(status, W - 8, "Hold the pad's pair button", "Hold the pair button");
        }
        L("pair: %d", (int)r);
        break;
    }
    case M_IDLE:
        pending_act = PA_IDLE;
        close_overlay();
        return;
    case M_KILL:
        if (!confirm_kill) { confirm_kill = 1; break; }
        confirm_kill = 0;
        pending_act = PA_KILL;
        close_overlay();
        return;
    }
    status_at = ticks;
    refresh_info();
    REDRAW();
}

static void volume(int d)
{
    R(RSVC_OVL_VOLUME, d, 0, 0);
    refresh_info();
    REDRAW();
}

static void left_right(int d)
{
    int it = items[sel];
    if (it == M_VOL) volume(d);
    else if (it == M_BRIGHT) { bright_step(d); REDRAW(); }
    else if (it == M_PAIR && (confirm_forget || (info.pad_bonded && !info.pad_pair_s))) {
        confirm_forget = !confirm_forget;
        status[0] = 0;
        REDRAW();
    }
}

static int gui_onkey(GUI *data, GUI_MSG *msg)
{
    (void)data;
    int m = msg->gbsmsg->msg, k = msg->gbsmsg->submess;
    L("key %#x msg %#x sel %d", k, m, sel);
    if (m != KEY_DOWN && m != LONG_PRESS) return 0;
    switch (k) {
    case UP_BUTTON: case '2': sel = (sel + n_items - 1) % n_items; confirm_kill = confirm_forget = 0; REDRAW(); break;
    case DOWN_BUTTON: case '8': sel = (sel + 1) % n_items; confirm_kill = confirm_forget = 0; REDRAW(); break;
    case LEFT_BUTTON: case '4': left_right(-1); break;
    case RIGHT_BUTTON: case '6': left_right(1); break;
    case VOL_UP_BUTTON: volume(1); break;
    case VOL_DOWN_BUTTON: volume(-1); break;
    case ENTER_BUTTON: case '5': case LEFT_SOFT: if (m == KEY_DOWN) do_item(items[sel]); break;
    case RIGHT_SOFT: case RED_BUTTON: if (m == KEY_DOWN) close_overlay(); break;
    }
    return 0;
}
static int gui_m8(void) { return 0; }
static int gui_m9(void) { return 0; }
static GUI_METHODS gui_methods = { gui_onredraw, gui_oncreate, gui_onclose, gui_onfocus, gui_onunfocus, gui_onkey, NULL,
                                   kill_data, gui_m8, gui_m9, NULL };
static RECT gui_rect;

static void ovl_oncreate(CSM_RAM *data)
{
    OVL_CSM *csm = (OVL_CSM *)data;
    csm->csm.state = CSM_STATE_OPEN;
    csm->csm.unk1 = 0;
    StoreXYWHtoRECT(&gui_rect, 0, 0, W, H);
    GUI *gui = malloc(sizeof(GUI));
    zeromem(gui, sizeof(GUI));
    gui->canvas = &gui_rect;
    gui->methods = &gui_methods;
    gui->flag30 = 2;
    gui->item_ll.data_mfree = (mfree_func_t)mfree_adr();
    csm->gui_id = gui_id = CreateGUI(gui);
}

static void ovl_onclose(CSM_RAM *csm)
{
    (void)csm;
    ovl_csm_id = 0;
    gui_id = 0;
    focused = 0;
    if (rs) R(RSVC_OVL_GRAB, 0, 0, 0);
    if (pending_act) GBS_StartTimerProc(&act_tmr, 65, act_proc);   /* ~300 ms: the app below redraws first */
}

static int ovl_onmessage(CSM_RAM *data, GBS_MSG *msg)
{
    OVL_CSM *csm = (OVL_CSM *)data;
    if (msg->msg == MSG_GUI_DESTROYED && (int)msg->data0 == csm->gui_id) csm->csm.state = CSM_STATE_CLOSED;
    return 1;
}

static const int minus11 = -11;
static uint16_t ovl_name_body[40];
static struct { CSM_DESC desc; WSHDR name; } OVLCSM = {
    { ovl_onmessage, ovl_oncreate,
#ifdef NEWSGOLD
      0, 0, 0, 0,
#endif
      ovl_onclose, sizeof(OVL_CSM), 1, &minus11 },
    { ovl_name_body, NAMECSM_MAGIC1, NAMECSM_MAGIC2, 0x0, sizeof(ovl_name_body) - 1, 0 }
};

static void open_overlay(void)
{
    if (ovl_csm_id) return;
    if (!bg) {
        bg = malloc(W * H * 2);
        bg_img.w = W, bg_img.h = H, bg_img.bpnum = 8, bg_img.bitmap = (uint8_t *)bg;
    }
    if (bg && R(RSVC_OVL_FRAME, bg, RSVC_OVLF_DIM, 0) < 0) { mfree(bg); bg = NULL; }
    if (!ws) ws = AllocWS(128);
    CSMROOT *root = CSM_root();
    CSM_RAM *top_csm = root && root->csm_q ? (CSM_RAM *)root->csm_q->csm.last : NULL;
    below_id = top_csm ? top_csm->id : 0;
    status[0] = 0;
    status_bad = 0;
    confirm_kill = confirm_forget = 0;
    n_items = 0;
    sel = top = 0;
    refresh_info();
    R(RSVC_OVL_GRAB, 1, 0, 0);
    OVL_CSM c;
    LockSched();
    wsprintf(&OVLCSM.name, "%t", "EL71 overlay");
    ovl_csm_id = CreateCSM(&OVLCSM.desc, &c, 0);
    UnlockSched();
    open_count++;
    L("open #%u: csm %d, below %d, %d items, files to %s", (unsigned)open_count, ovl_csm_id, below_id, n_items,
      info_new && info.files_to == RSVC_FILES_CARD ? "card" : "Nokia");
    if (!ovl_csm_id) R(RSVC_OVL_GRAB, 0, 0, 0);
}

/* a recording we started ended by itself (card full, time limit, write error): say so */
static void rec_check(void)
{
    rsvc_ovl_info_t v;
    memset(&v, 0, sizeof v);
    v.size = sizeof v;
    R(RSVC_OVL_INFO, &v, 0, 0);
    if (v.rec) return;
    rec_watch = 0;
    if (!v.rec_end) return;
    const char *why = v.rec_end == -RSVC_ENOSPC ? (v.size >= sizeof v && v.files_to == RSVC_FILES_CARD ? "card full" : "no space")
                    : v.rec_end == -RSVC_ETIMEDOUT ? "time limit" : "write error";
    char m[64];
    snprintf(m, sizeof m, "Recording stopped: %s (saved)", why);
    L("%s", m);
    if (ovl_csm_id) { snprintf(status, sizeof status, "%s", m); status_bad = v.rec_end != -RSVC_ETIMEDOUT; status_at = ticks; }
    else ShowMSG(1, (int)m);
}

/* ---- the daemon: one GBS timer ---- */
static GBSTMR poll_tmr;

static void poll_proc(GBSTMR *t)
{
    (void)t;
    ticks++;
    if (probe()) {
        int32_t n = R(RSVC_OVL_POLL, 0, 0, 0);
        for (; n > 0; n--) {
            if (ovl_csm_id) close_overlay();
            else if (!pending_act) open_overlay();
        }
        if (rec_watch && ticks % 10 == 0) rec_check();
        if (ovl_csm_id && focused && ticks % 10 == 0) {     /* once a second: clock, recording time, pairing */
            refresh_info();
            REDRAW();
        }
    }
    GBS_StartTimerProc(&poll_tmr, rs ? POLL_TICKS : 217, poll_proc);   /* no runner (yet): look once a second */
}

/* the hop to MMI: a CSM without a GUI, closed again on its first message (which runs in MMI) */
static int hop_done;
static void hop_oncreate(CSM_RAM *data) { data->state = CSM_STATE_OPEN; data->unk1 = 0; }
static void hop_onclose(CSM_RAM *data) { (void)data; }
static int hop_onmessage(CSM_RAM *data, GBS_MSG *msg)
{
    (void)msg;
    if (!hop_done && GBS_GetCurCepid() == MMI_CEPID) {
        hop_done = 1;
        GBS_DelTimer(&poll_tmr);
        GBS_StartTimerProc(&poll_tmr, POLL_TICKS, poll_proc);
        L("poll timer moved to MMI");
    }
    if (hop_done) data->state = CSM_STATE_CLOSED;
    return 1;
}
static uint16_t hop_name_body[40];
static struct { CSM_DESC desc; WSHDR name; } HOPCSM = {
    { hop_onmessage, hop_oncreate,
#ifdef NEWSGOLD
      0, 0, 0, 0,
#endif
      hop_onclose, sizeof(CSM_RAM), 1, &minus11 },
    { hop_name_body, NAMECSM_MAGIC1, NAMECSM_MAGIC2, 0x0, sizeof(hop_name_body) - 1, 0 }
};

int main(char *exename, char *fname)
{
    (void)exename; (void)fname;
    load_ini();
    int cep = GBS_GetCurCepid();
    L("start in process %04x%s", cep, cep == MMI_CEPID ? " (MMI)" : ": the poll timer moves to MMI");
    GBS_StartTimerProc(&poll_tmr, 217, poll_proc);      /* until the hop (or for good when started in MMI) */
    if (cep != MMI_CEPID) {
        CSM_RAM c;
        LockSched();
        wsprintf(&HOPCSM.name, "%t", "el71ovl");
        CreateCSM(&HOPCSM.desc, &c, 0);
        UnlockSched();
    }
    return 0;
}
