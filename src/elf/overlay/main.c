/* el71ovl — game overlay daemon for the el71-native runner on the Nokia 2780 (runner services 0x700, rsvc_proto.h).
 *
 * Install: 4:\ZBin\Daemons\el71ovl_ELKA.elf (ElfPack starts it at boot).  Optional 4:\ZBin\etc\el71ovl.ini:
 *     rec_limit = 600        recording time limit, s (runner max 3600)
 *     shot_to_card = 0       1: every screenshot is also copied to 4:\Pictures
 *     close_after_shot = 0   1: the overlay closes after a screenshot
 * The Xbox button of the gamepad opens a full-screen overlay over whatever runs (firmware menus, Java, ELF games;
 * the runner counts the presses and freezes the frame of the press, so it works even while a game holds the screen
 * through direct present or reads the pad raw).  The overlay shows the frozen frame darkened, the info (clock, pad
 * battery, fps before the press, EL71 / Nokia free RAM, free space) and a menu: screenshot, recording start / stop,
 * volume, copy the last screenshot to 4:\Pictures, idle screen, close the application below, close.
 * Keys: d-pad / joystick up-down = choose, OK / pad A = do, left-right = volume on the volume row, VOL+ / VOL- =
 * volume anywhere, right soft / pad B / red / the Xbox button again = close.  While open, the pad's keys go to the
 * overlay and games see an idle pad (rsvc GRAB).
 * The daemon has no CSM of its own: a GBS timer polls RSVC_OVL_POLL every ~100 ms; the overlay is a CSM + GUI made
 * on demand.  The timer must run in the MMI process: ElfPack may start daemons in the HELPER process, and an ELF game
 * that runs its game loop there (SUBPROC: OpenLara, Tux Racer, Duke3D) keeps HELPER busy for the whole game, so a
 * HELPER timer never fired while the game ran (seen with OpenLara, 2026-12-10: no poll for the whole game, the
 * overlay could not open).  main() started outside MMI makes a short-lived CSM; its first message (in MMI) moves the
 * timer to MMI and closes that CSM.  The runner entry (swilib 0x3F9) is probed before each use until it is there (it appears a while after
 * ElfPack starts the daemons).  On a real EL71 / an older runner it just keeps probing quietly (a timer, no UI). */
#include <stdarg.h>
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

/* ---- settings ---- */
static int cfg_rec_limit = 600, cfg_shot_to_card, cfg_close_after_shot, cfg_log;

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
            else if (!strcmp(k, "shot_to_card")) cfg_shot_to_card = v;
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
static char status[96];
static char last_shot[48];
static int sel, confirm_kill;
static uint32_t open_count;

enum { M_SHOT, M_REC, M_VOL, M_PAD, M_COPY, M_IDLE, M_KILL, M_N };

static const char c_white[4] = { 0xFF, 0xFF, 0xFF, 0x64 }, c_grey[4] = { 0xB0, 0xB0, 0xB0, 0x64 },
                  c_panel[4] = { 0x10, 0x18, 0x28, 0x64 }, c_sel[4] = { 0x20, 0x60, 0xC0, 0x64 },
                  c_line[4] = { 0x50, 0x70, 0xA0, 0x64 }, c_red[4] = { 0xFF, 0x30, 0x30, 0x64 },
                  c_green[4] = { 0x60, 0xE0, 0x60, 0x64 }, c_none[4] = { 0, 0, 0, 0 };

static void text(const char *s, int x1, int y1, int x2, int y2, int font, int align, const char *pen)
{
    wsprintf(ws, "%t", s);
    DrawString(ws, x1, y1, x2, y2, font, align, pen, c_none);
}

static int32_t pad_mode = -1;     /* RSVC_PAD_MODE: 0 direct, 1 key emulation, < 0 not offered */
static void refresh_info(void)
{
    memset(&info, 0, sizeof info);
    info.size = sizeof info;
    if (rs) R(RSVC_OVL_INFO, &info, 0, 0);
    pad_mode = rs && (feats & RSVC_F_PADMODE) ? R(RSVC_PAD_MODE, RSVC_PADM_QUERY, 0, 0) : -1;
}

static void mb(char *b, int n, uint32_t kb)             /* 4.4M / 120M */
{
    if (kb < 10240) snprintf(b, n, "%u.%uM", (unsigned)(kb >> 10), (unsigned)((kb & 1023) * 10 >> 10));
    else snprintf(b, n, "%uM", (unsigned)(kb >> 10));
}

static const char *item_text(int i, char *b, int n)
{
    switch (i) {
    case M_SHOT: return "Screenshot";
    case M_REC:
        if (info.rec) snprintf(b, n, "Stop REC %u:%02u", (unsigned)(info.rec_ms / 60000), (unsigned)(info.rec_ms / 1000 % 60));
        else snprintf(b, n, "Record video");
        return b;
    case M_VOL:
        if (info.volume_db <= -99) snprintf(b, n, "Volume mute  < >");
        else snprintf(b, n, "Volume %d dB  < >", (int)info.volume_db);
        return b;
    case M_PAD:
        if (pad_mode < 0) return "Pad mode: -";
        return pad_mode == RSVC_PADM_KEYS ? "Pad: keys (emulation)" : "Pad: direct (games)";
    case M_COPY: return "Shot to card";
    case M_IDLE: return "Idle screen";
    case M_KILL: return confirm_kill ? "Close app? OK!" : "Close app";
    }
    return "";
}

static void gui_onredraw(GUI *data)
{
    (void)data;
    if (bg) DrawIMGHDR(0, 0, &bg_img);
    else DrawRectangle(0, 0, W - 1, H - 1, 0, c_panel, c_panel);
    int fs = FONT_SMALL, fh = GetFontYSIZE(fs) + 2;
    if (fh < 12 || fh > 40) fh = 20;
    char b[64], b2[24];
    /* header: clock, free space on the Nokia */
    DrawRectangle(0, 0, W - 1, fh + 3, 0, c_panel, c_panel);
    TDate d;
    TTime t;
    GetDateTime(&d, &t);
    snprintf(b, sizeof b, "%02u:%02u", t.hour, t.min);
    text(b, 4, 2, W - 1, fh + 2, fs, TEXT_ALIGNLEFT, c_white);
    snprintf(b, sizeof b, "%u MB free", (unsigned)info.disk_free_mb);
    text(b, 0, 2, W - 5, fh + 2, fs, TEXT_ALIGNRIGHT, info.disk_free_mb < 300 ? c_red : c_grey);
    /* info: pad, fps before the press; free RAM EL71 / Nokia */
    int y = fh + 7;
    DrawRectangle(4, y - 2, W - 5, y + 2 * fh + 1, 0, c_line, c_panel);
    if (info.pad_state == RSVC_PAD_ST_READY && info.pad_battery >= 0) snprintf(b, sizeof b, "Pad %d%%", (int)info.pad_battery);
    else snprintf(b, sizeof b, "Pad %s", info.pad_state == RSVC_PAD_ST_READY ? "on" : info.pad_state ? "off" : "-");
    snprintf(b2, sizeof b2, "  %u.%u fps", (unsigned)(info.fps_x10 / 10), (unsigned)(info.fps_x10 % 10));
    strcat(b, b2);
    text(b, 10, y, W - 10, y + fh, fs, TEXT_ALIGNLEFT, c_white);
    y += fh;
    mb(b2, sizeof b2, (uint32_t)GetFreeRamAvail() >> 10);
    snprintf(b, sizeof b, "RAM %s / ", b2);
    mb(b2, sizeof b2, info.host_mem_kb);
    strcat(b, b2);
    text(b, 10, y, W - 10, y + fh, fs, TEXT_ALIGNLEFT, c_white);
    /* menu */
    y += fh + 6;
    for (int i = 0; i < M_N; i++) {
        int y2 = y + fh + 1;
        DrawRectangle(4, y, W - 5, y2, 0, i == sel ? c_sel : c_panel, i == sel ? c_sel : c_panel);
        text(item_text(i, b, sizeof b), 12, y + 1, W - 12, y2, fs, TEXT_ALIGNLEFT, i == M_REC && info.rec ? c_red : c_white);
        y = y2 + 2;
    }
    /* status line */
    DrawRectangle(0, H - fh - 3, W - 1, H - 1, 0, c_panel, c_panel);
    text(status[0] ? status : "B / Xbox: back", 4, H - fh - 1, W - 4, H - 1, fs, TEXT_ALIGNLEFT, status[0] ? c_green : c_grey);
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

static void act_proc(GBSTMR *t)
{
    (void)t;
    int a = pending_act;
    pending_act = PA_NONE;
    if (a == PA_REC && rs) {
        int32_t r = R(RSVC_OVL_REC, 1, cfg_rec_limit, 0);
        if (r < 0) {
            char m[64];
            snprintf(m, sizeof m, "Recording failed: %s", r == -RSVC_ENOSPC ? "no space (< 200 MB)" : r == -RSVC_EALREADY ? "already on" : "error");
            ShowMSG(1, (int)m);
        }
    } else if (a == PA_IDLE) {
        GBS_SendMessage(MMI_CEPID, KEY_DOWN, RED_BUTTON);
        GBS_SendMessage(MMI_CEPID, KEY_UP, RED_BUTTON);
    } else if (a == PA_KILL) {
        CSMROOT *root = CSM_root();
        if (below_id && below_id != root->idle_id && FindCSMbyID(below_id)) CloseCSM(below_id);
    }
}

static void copy_to_card(void)
{
    if (!last_shot[0]) { snprintf(status, sizeof status, "No shot yet"); return; }
    unsigned err;
    if (!isdir("4:\\Pictures", &err)) sys_mkdir("4:\\Pictures", &err);
    char path[96];
    snprintf(path, sizeof path, "4:\\Pictures\\%s", last_shot);
    int fd = sys_open(path, A_WriteOnly | A_Create | A_Truncate | A_BIN, P_READ | P_WRITE, &err);
    if (fd < 0) { L("copy: open %s failed, err %u", path, err); snprintf(status, sizeof status, "Card: no file"); return; }
    char *b = malloc(16384);
    uint32_t off = 0;
    int32_t n = -1;
    while (b && (n = R(RSVC_OVL_SHOT_READ, b, 16384, off)) > 0) {
        if (sys_write(fd, b, n, &err) != n) { n = -1; break; }
        off += (uint32_t)n;
    }
    sys_close(fd, &err);
    free(b);
    L("copy %s: %u bytes, last %d, err %u", path, (unsigned)off, (int)n, err);
    if (n < 0) { sys_unlink(path, &err); snprintf(status, sizeof status, "Card: failed"); return; }
    snprintf(status, sizeof status, "On card %uK", (unsigned)(off >> 10));
}

static void do_item(int i)
{
    L("item %d", i);
    if (i != M_KILL) confirm_kill = 0;
    rsvc_ovl_file_t fi;
    memset(&fi, 0, sizeof fi);
    fi.size = sizeof fi;
    switch (i) {
    case M_SHOT: {
        int32_t r = R(RSVC_OVL_SHOT, &fi, RSVC_SHOT_FROZEN, 0);
        if (r < 0) { snprintf(status, sizeof status, "Shot failed %d", (int)r); break; }
        snprintf(last_shot, sizeof last_shot, "%s", fi.name);
        snprintf(status, sizeof status, "Shot saved %uK", (unsigned)(fi.bytes >> 10));
        if (cfg_shot_to_card) copy_to_card();
        if (cfg_close_after_shot) { close_overlay(); return; }
        break;
    }
    case M_REC:
        refresh_info();
        if (info.rec) {
            int32_t r = R(RSVC_OVL_REC, 0, 0, &fi);
            if (r < 0) snprintf(status, sizeof status, "Stop failed (%d)", (int)r);
            else snprintf(status, sizeof status, "Video saved %uM", (unsigned)(fi.bytes >> 20));
        } else {                        /* start once the game is back on the screen */
            pending_act = PA_REC;
            close_overlay();
            return;
        }
        break;
    case M_VOL:
        break;
    case M_PAD:
        if (pad_mode >= 0) {
            int32_t r = R(RSVC_PAD_MODE, pad_mode == RSVC_PADM_KEYS ? RSVC_PADM_DIRECT : RSVC_PADM_KEYS, 0, 0);
            if (r < 0) snprintf(status, sizeof status, "Pad mode failed %d", (int)r);
            else snprintf(status, sizeof status, r == RSVC_PADM_KEYS ? "Pad: EL71 keys only" : "Pad: games read it");
        }
        break;
    case M_COPY:
        copy_to_card();
        break;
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
    refresh_info();
    REDRAW();
}

static void volume(int d)
{
    R(RSVC_OVL_VOLUME, d, 0, 0);
    refresh_info();
    REDRAW();
}

static int gui_onkey(GUI *data, GUI_MSG *msg)
{
    (void)data;
    int m = msg->gbsmsg->msg, k = msg->gbsmsg->submess;
    L("key %#x msg %#x sel %d", k, m, sel);
    if (m != KEY_DOWN && m != LONG_PRESS) return 0;
    switch (k) {
    case UP_BUTTON: case '2': sel = (sel + M_N - 1) % M_N; confirm_kill = 0; REDRAW(); break;
    case DOWN_BUTTON: case '8': sel = (sel + 1) % M_N; confirm_kill = 0; REDRAW(); break;
    case LEFT_BUTTON: case '4': if (sel == M_VOL) volume(-1); break;
    case RIGHT_BUTTON: case '6': if (sel == M_VOL) volume(1); break;
    case VOL_UP_BUTTON: volume(1); break;
    case VOL_DOWN_BUTTON: volume(-1); break;
    case ENTER_BUTTON: case '5': if (m == KEY_DOWN) do_item(sel); break;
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
    CSM_RAM *top = root && root->csm_q ? (CSM_RAM *)root->csm_q->csm.last : NULL;
    below_id = top ? top->id : 0;
    status[0] = 0;
    confirm_kill = 0;
    sel = 0;
    refresh_info();
    R(RSVC_OVL_GRAB, 1, 0, 0);
    OVL_CSM c;
    LockSched();
    wsprintf(&OVLCSM.name, "%t", "EL71 overlay");
    ovl_csm_id = CreateCSM(&OVLCSM.desc, &c, 0);
    UnlockSched();
    open_count++;
    L("open #%u: csm %d, below %d", (unsigned)open_count, ovl_csm_id, below_id);
    if (!ovl_csm_id) R(RSVC_OVL_GRAB, 0, 0, 0);
}

/* ---- the daemon: one GBS timer ---- */
static GBSTMR poll_tmr;
static unsigned ticks;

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
        if (ovl_csm_id && focused && ticks % 10 == 0) {     /* once a second: clock, recording time */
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
