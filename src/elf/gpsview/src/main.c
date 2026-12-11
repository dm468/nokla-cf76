/*
 * GPS View - GPS status screen for the Siemens EL71 sw45 running on the el71-native runner (Nokia 2780).
 *
 * The fix comes from the Nokia's own GNSS receiver through the runner services entry (swilib 0x3F9, group 0x800,
 * rsvc_proto.h): GPS_OPEN when started, GPS_GET + GPS_SATS twice a second, GPS_CLOSE on exit.  On a real EL71 or an
 * older runner (no RSVC_F_GPS) it says so and does nothing else.
 * Screen: state (searching / fix / paused), latitude, longitude, altitude, speed + course, accuracy + HDOP,
 * satellites used / heard, UTC time of the fix, time to first fix, SNR bars of the strongest satellites
 * (green = used in the fix, grey = heard, outline = searched).
 * Keys: left soft / OK = coordinate format (degrees / deg min / deg min sec), right soft = exit; red is ignored.
 * Closing the flip (= EL71 slider) makes the firmware close the app ~3 s later (seen on the phone 2026-12-11), so the
 * GPS session ends with it.
 * The runner stops the receiver by itself while EL71 sleeps (screen dark / keypad locked / flip closed) and starts
 * it again when EL71 wakes: the screen then says "Paused", then "Searching" until the fix is back.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <swilib.h>
#include "rsvc_proto.h"

#define APP_NAME   "GPS View"
#define POLL_TICKS 108                  /* ~0.5 s (1 tick = 4.615 ms) */
#define NBARS      12

extern const int __sys_switab_addres[] __attribute__((weak));
static rsvc_fn rs;
#define R(op, a, b, c) rs((op), (uint32_t)(a), (uint32_t)(b), (uint32_t)(c))

static int handle;                      /* > 0 session open; < 0 error of OPEN */
static int no_service;                  /* 1: no runner entry, 2: runner without GPS */
static rsvc_gps_t g;
static rsvc_gps_sat_t sats[RSVC_GPS_MAX_SATS];
static int nsats, fmt;
static GBSTMR tmr;
static int gui_id;
static WSHDR *ws;

static int probe(void) {
	if (rs) return 1;
	uint32_t e = __sys_switab_addres ? (uint32_t)__sys_switab_addres[RSVC_SWI] : 0;
	if (e - RSVC_SLOT_LO >= RSVC_SLOT_HI - RSVC_SLOT_LO) { no_service = 1; return 0; }
	rsvc_fn f = (rsvc_fn)e;
	rsvc_info_t inf;
	memset(&inf, 0, sizeof inf);
	inf.size = sizeof inf;
	if (f(RSVC_PROBE, (uint32_t)&inf, 0, 0) < 1 || !(inf.features & RSVC_F_GPS)) { no_service = 2; return 0; }
	no_service = 0;
	rs = f;
	return 1;
}

static void Poll(void) {
	if (!rs && !probe()) return;
	if (handle <= 0) {
		handle = R(RSVC_GPS_OPEN, 0, 0, 0);
		if (handle <= 0) return;
	}
	memset(&g, 0, sizeof g);
	g.size = sizeof g;
	int st = R(RSVC_GPS_GET, handle, &g, 0);
	if (st == -RSVC_EBADF) { handle = 0; return; }   /* closed by the runner (we were silent too long): reopen */
	int n = R(RSVC_GPS_SATS, handle, sats, RSVC_GPS_MAX_SATS);
	nsats = n > 0 ? n : 0;
}

static void Tick(GBSTMR *t) {
	(void)t;
	Poll();
	if (gui_id && IsGuiOnTop(gui_id)) DirectRedrawGUI_ID(gui_id);
	GBS_StartTimerProc(&tmr, POLL_TICKS, Tick);
}

/* ------------------------------------------------------------------------- formatting */

static void coord_text(char *s, int32_t v, int lat) {
	char h = lat ? (v < 0 ? 'S' : 'N') : (v < 0 ? 'W' : 'E');
	uint32_t a = (uint32_t)(v < 0 ? -(int64_t)v : v);          /* deg x 1e7 */
	uint32_t d = a / 10000000u, f = a % 10000000u;
	if (fmt == 0) sprintf(s, "%u.%06u\xB0 %c", (unsigned)d, (unsigned)((f + 5) / 10), h);
	else {
		uint64_t m10k = (uint64_t)f * 60 / 1000;                /* minutes x 1e4 */
		if (fmt == 1) sprintf(s, "%u\xB0 %02u.%04u' %c", (unsigned)d, (unsigned)(m10k / 10000), (unsigned)(m10k % 10000), h);
		else {
			uint64_t s100 = (uint64_t)f * 3600 / 100000;        /* seconds x 100 */
			sprintf(s, "%u\xB0 %02u' %02u.%02u\" %c", (unsigned)d, (unsigned)(s100 / 6000), (unsigned)(s100 / 100 % 60),
				(unsigned)(s100 % 100), h);
		}
	}
}

/* Unix ms -> "YYYY-MM-DD hh:mm:ss UTC" */
static void utc_text(char *s, uint64_t ms) {
	int64_t secs = (int64_t)(ms / 1000);
	int64_t days = secs / 86400, rem = secs % 86400;
	/* civil from days (H. Hinnant) */
	int64_t z = days + 719468, era = z / 146097;
	unsigned doe = (unsigned)(z - era * 146097);
	unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
	int64_t y = (int64_t)yoe + era * 400;
	unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
	unsigned mp = (5 * doy + 2) / 153, d = doy - (153 * mp + 2) / 5 + 1, m = mp < 10 ? mp + 3 : mp - 9;
	if (m <= 2) y++;
	sprintf(s, "%02u:%02u:%02u %02u.%02u.%04d", (unsigned)(rem / 3600), (unsigned)(rem / 60 % 60), (unsigned)(rem % 60),
		d, m, (int)y);
}

static void dist_text(char *s, uint32_t cm) {
	if (cm < 1000) sprintf(s, "%u.%u m", (unsigned)(cm / 100), (unsigned)(cm % 100 / 10));
	else if (cm < 100000) sprintf(s, "%u m", (unsigned)((cm + 50) / 100));
	else sprintf(s, "%u.%u km", (unsigned)(cm / 100000), (unsigned)(cm % 100000 / 10000));
}

static const char *state_text(void) {
	if (no_service == 1) return "No runner";
	if (no_service == 2) return "No GPS";
	if (handle < 0) return "Error";
	switch (g.state) {
	case RSVC_GPS_ST_STARTING: return "Starting";
	case RSVC_GPS_ST_SEARCH: return "Searching";
	case RSVC_GPS_ST_FIX: return "Fix";
	case RSVC_GPS_ST_PAUSED: return "Paused";
	case RSVC_GPS_ST_ERROR: return "GPS error";
	}
	return "Off";
}

/* ------------------------------------------------------------------------- drawing */

#define COL_FG      100
#define COL_BG      101
#define COL_HDR_FG  102
#define COL_HDR_BG  103
static const char *pal(int i) { return GetPaletteAdrByColorIndex(i); }
static const char C_OK[4] = { 0x10, 0xA0, 0x30, 0x64 };
static const char C_WARN[4] = { 0xE0, 0x90, 0x10, 0x64 };
static const char C_ERR[4] = { 0xD0, 0x10, 0x10, 0x64 };
static const char C_GREY[4] = { 0x90, 0x90, 0x90, 0x64 };
static const char C_NONE[4] = { 0, 0, 0, 0 };

static void text(const char *s, int x1, int y1, int x2, int y2, int font, int align, const char *col) {
	wsprintf(ws, "%t", s);
	DrawString(ws, x1, y1, x2, y2, font, align | TEXT_NOFORMAT, col, C_NONE);
}

static void gui_onredraw(GUI *data) {
	(void)data;
	const int W = ScreenW(), H = ScreenH();
	const int fs = FONT_SMALL, fb = FONT_SMALL_BOLD, fm = FONT_MEDIUM_BOLD;
	const int hs = GetFontYSIZE(fs), hm = GetFontYSIZE(fm);
	const int lh = hs + 3;
	const int top = YDISP, body = top + hm + 8, bottom = H - (hm + 6);
	char s[64], tint[4];
	const char *fg = pal(COL_FG);
	memcpy(tint, fg, 3);
	tint[3] = 30;

	DrawRectangle(0, top, W - 1, H - 1, 0, pal(COL_BG), pal(COL_BG));
	DrawRectangle(0, top, W - 1, body - 1, 0, pal(COL_HDR_BG), pal(COL_HDR_BG));
	DrawLine(0, body - 1, W - 1, body - 1, 0, tint);
	text("GPS", 6, top + 4, W - 7, body - 1, fm, TEXT_ALIGNLEFT, pal(COL_HDR_FG));
	const int live = !no_service && handle > 0;
	const char *sc = !live ? C_ERR : g.state == RSVC_GPS_ST_FIX ? C_OK : g.state == RSVC_GPS_ST_ERROR ? C_ERR : C_WARN;
	text(state_text(), 60, top + 4 + hm - GetFontYSIZE(fb) - 1, W - 7, body - 1, fb, TEXT_ALIGNRIGHT, sc);

	int y = body + 4;
	const int xv = 58;                           /* value column */
#define ROWT(label, val, col) do { text(label, 6, y, xv - 2, y + lh, fs, TEXT_ALIGNLEFT, C_GREY); \
	text(val, xv, y, W - 4, y + lh, fs, TEXT_ALIGNLEFT, col); y += lh; } while (0)
	if (!live) {
		const char *why = no_service == 1 ? "Needs the el71-native runner (Nokia 2780)." :
			no_service == 2 ? "This runner has no GPS service (rsvc 0x800)." :
			handle == -RSVC_ENODEV ? "The Nokia's GNSS engine is not reachable." :
			handle == -RSVC_EMFILE ? "Too many GPS sessions open." : "Could not open GPS.";
		text(why, 6, y, W - 6, y + 4 * lh, fs, TEXT_ALIGNLEFT, fg);
	} else {
		const int has = g.valid & RSVC_GPSV_POS;
		const char *vc = g.state == RSVC_GPS_ST_FIX ? fg : C_GREY;  /* old fix: grey */
		if (has) coord_text(s, g.lat_e7, 1); else strcpy(s, "-");
		ROWT("Lat", s, vc);
		if (has) coord_text(s, g.lon_e7, 0); else strcpy(s, "-");
		ROWT("Lon", s, vc);
		if (has && (g.valid & RSVC_GPSV_ALT)) sprintf(s, "%d m", (int)(g.alt_cm >= 0 ? g.alt_cm + 50 : g.alt_cm - 50) / 100);
		else strcpy(s, "-");
		ROWT("Alt", s, vc);
		if (has && (g.valid & RSVC_GPSV_SPEED)) {
			uint32_t kmh10 = (uint32_t)((uint64_t)g.speed_cms * 36 / 100);
			int n = sprintf(s, "%u.%u km/h", (unsigned)(kmh10 / 10), (unsigned)(kmh10 % 10));
			if ((g.valid & RSVC_GPSV_COURSE) && g.speed_cms >= 50) sprintf(s + n, "  %u\xB0", (unsigned)((g.course_cdeg + 50) / 100 % 360));
		} else strcpy(s, "-");
		ROWT("Spd", s, vc);
		if (has && (g.valid & RSVC_GPSV_HACC)) {
			strcpy(s, "\xB1");
			dist_text(s + 1, g.hacc_cm);
			if (g.valid & RSVC_GPSV_DOP) sprintf(s + strlen(s), "  HDOP %u.%u", g.hdop_x100 / 100, g.hdop_x100 % 100 / 10);
		} else strcpy(s, "-");
		ROWT("Acc", s, vc);
		sprintf(s, "%u used, %u heard", g.sats_used, g.sats_view);
		ROWT("Sats", s, fg);
		if (has && (g.valid & RSVC_GPSV_TIME)) utc_text(s, g.utc_ms_lo | (uint64_t)g.utc_ms_hi << 32);
		else strcpy(s, "-");
		ROWT("UTC", s, vc);
		if (g.state == RSVC_GPS_ST_PAUSED) strcpy(s, "paused (EL71 asleep)");
		else if (g.ttff_ms) sprintf(s, "TTFF %u s", (unsigned)((g.ttff_ms + 500) / 1000));
		else if (g.run_ms) sprintf(s, "searching %u s", (unsigned)(g.run_ms / 1000));
		else strcpy(s, "-");
		if (has && g.fix_age_ms != 0xFFFFFFFFu && g.state != RSVC_GPS_ST_FIX)
			sprintf(s + strlen(s), ", fix %us old", (unsigned)(g.fix_age_ms / 1000));
		ROWT("Time", s, fg);
	}
	/* SNR bars: the strongest NBARS satellites, 0..50 dB-Hz */
	const int by2 = bottom - hs - 4, by1 = y + 6;
	if (live && by2 - by1 > 20) {
		const int bw = (W - 12) / NBARS;
		DrawLine(4, by2, W - 5, by2, 0, tint);
		for (int i = 0; i < NBARS && i < nsats; i++) {
			const rsvc_gps_sat_t *v = &sats[i];
			int x = 6 + i * bw, hgt = (by2 - by1 - 2) * (v->snr_x10 > 500 ? 500 : v->snr_x10) / 500;
			const char *c = v->flags & RSVC_SAT_USED ? C_OK : C_GREY;
			if (hgt > 0) DrawRectangle(x + 2, by2 - hgt, x + bw - 3, by2 - 1, 0, c, c);
			else DrawRectangle(x + 2, by2 - 3, x + bw - 3, by2 - 1, 0, tint, C_NONE);
			char id[8];
			char sys = v->system == RSVC_GNSS_GLONASS ? 'R' : v->system == RSVC_GNSS_GALILEO ? 'E' :
				v->system == RSVC_GNSS_BDS || v->system == RSVC_GNSS_COMPASS ? 'C' : v->system == RSVC_GNSS_SBAS ? 'S' :
				v->system == RSVC_GNSS_QZSS ? 'J' : 'G';
			unsigned n = v->svid;
			if (v->system == RSVC_GNSS_GLONASS && n >= 65) n -= 64;
			else if (v->system == RSVC_GNSS_GALILEO && n >= 301) n -= 300;
			else if (v->system == RSVC_GNSS_BDS && n >= 201) n -= 200;
			if (n < 100) sprintf(id, "%c%u", sys, n);
			else sprintf(id, "%u", n);
			text(id, x, by2 + 1, x + bw, by2 + hs + 2, fs, TEXT_ALIGNMIDDLE, fg);
		}
		if (!nsats) text("no satellites heard yet", 6, (by1 + by2) / 2 - hs / 2, W - 6, by2, fs, TEXT_ALIGNMIDDLE, C_GREY);
	}
	/* soft keys */
	DrawRectangle(0, bottom, W - 1, H - 1, 0, pal(COL_HDR_BG), pal(COL_HDR_BG));
	DrawLine(0, bottom, W - 1, bottom, 0, tint);
	text(live ? (fmt == 0 ? "DMM" : fmt == 1 ? "DMS" : "Deg") : "", 6, bottom + 3, W / 2, H - 1, fm, TEXT_ALIGNLEFT, pal(COL_HDR_FG));
	text("Exit", W / 2, bottom + 3, W - 7, H - 1, fm, TEXT_ALIGNRIGHT, pal(COL_HDR_FG));
}

static void gui_oncreate(GUI *data, malloc_func_t malloc_fn) {
	data->state = CSM_GUI_STATE_UNFOCUSED;
	ws = AllocWS(128);
}

static void gui_onclose(GUI *data, mfree_func_t mfree_fn) {
	data->state = CSM_GUI_STATE_CLOSED;
	FreeWS(ws);
	ws = NULL;
}

static void gui_onfocus(GUI *data, malloc_func_t malloc_fn, mfree_func_t mfree_fn) {
	data->state = CSM_GUI_STATE_FOCUSED;
	DisableIDLETMR();
#ifdef ELKA
	DisableIconBar(0);
#endif
}

static void gui_onunfocus(GUI *data, mfree_func_t mfree_fn) {
	if (data->state != CSM_GUI_STATE_FOCUSED) return;
	data->state = CSM_GUI_STATE_UNFOCUSED;
}

static int gui_onkey(GUI *data, GUI_MSG *msg) {
	int m = msg->gbsmsg->msg, k = msg->gbsmsg->submess;
	if (m != KEY_DOWN) return 0;
	if (k == RIGHT_SOFT) return 1;                       /* close */
	if (k == RED_BUTTON) return 0;                       /* flip closed / red: stay open (the GPS session too) */
	if (k == LEFT_SOFT || k == ENTER_BUTTON) fmt = (fmt + 1) % 3;
	REDRAW();
	return 0;
}

static int gui_method8(void) { return 0; }
static int gui_method9(void) { return 0; }

static GUI_METHODS gui_methods = {
	gui_onredraw, gui_oncreate, gui_onclose, gui_onfocus, gui_onunfocus, gui_onkey,
	NULL, kill_data, gui_method8, gui_method9, NULL,
};

static RECT gui_rect;
typedef struct { CSM_RAM csm; int gui_id; } MAIN_CSM;

static void maincsm_oncreate(CSM_RAM *data) {
	MAIN_CSM *csm = (MAIN_CSM *)data;
	csm->csm.state = CSM_STATE_OPEN;
	csm->csm.unk1 = 0;
	StoreXYWHtoRECT(&gui_rect, 0, YDISP, ScreenW(), ScreenH() - YDISP);
	GUI *gui = malloc(sizeof(GUI));
	zeromem(gui, sizeof(GUI));
	gui->canvas = &gui_rect;
	gui->methods = &gui_methods;
	gui->item_ll.data_mfree = mfree_adr();
	csm->gui_id = gui_id = CreateGUI(gui);
	Poll();
	GBS_StartTimerProc(&tmr, POLL_TICKS, Tick);
}

static void maincsm_onclose(CSM_RAM *csm) {
	GBS_DelTimer(&tmr);
	if (rs && handle > 0) R(RSVC_GPS_CLOSE, handle, 0, 0);
	handle = 0;
	gui_id = 0;
	kill_elf();
}

static int maincsm_onmessage(CSM_RAM *data, GBS_MSG *msg) {
	MAIN_CSM *csm = (MAIN_CSM *)data;
	if (msg->msg == MSG_GUI_DESTROYED && (int)msg->data0 == csm->gui_id)
		csm->csm.state = CSM_STATE_CLOSED;
	return 1;
}

static const int minus11 = -11;
static uint16_t maincsm_name_body[140];

static const struct {
	CSM_DESC maincsm;
	WSHDR maincsm_name;
} MAINCSM = {
	.maincsm = {
		maincsm_onmessage,
		maincsm_oncreate,
#ifdef NEWSGOLD
		0, 0, 0, 0,
#endif
		maincsm_onclose,
		sizeof(MAIN_CSM),
		1, &minus11
	},
	.maincsm_name = { maincsm_name_body, NAMECSM_MAGIC1, NAMECSM_MAGIC2, 0x0, sizeof(maincsm_name_body) - 1, 0 }
};

int main(char *exe, char *fname, void *p1) {
	MAIN_CSM main_csm;
	LockSched();
	wsprintf((WSHDR *)&MAINCSM.maincsm_name, APP_NAME);
	CreateCSM(&MAINCSM.maincsm, &main_csm, 0);
	UnlockSched();
	return 0;
}
