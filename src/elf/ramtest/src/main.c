/*
 * RAM Test - how much RAM can an elf get on the Siemens EL71 sw45 (real phone or a runner with a bigger elf heap).
 *
 * Built with __NO_LIBC: malloc/mfree/sprintf are the firmware's (swi 0x14 / 0x15 / 0x16), GetFreeRamAvail = swi 0x5F.
 * Start: record GetFreeRamAvail, then malloc 1 MB blocks from a GBS timer (a few per tick, the GUI stays live) until
 * NULL or MAXBLK. Each block is filled with an address- and index-dependent pattern and read back at once. After the
 * first NULL: try smaller sizes once (freed at once, only reported), then re-verify all blocks (a few per tick).
 * Grid: grey = not allocated, green = allocated + verified, red = corrupted, yellow = allocated, pending verify.
 * Keys: right soft = stop + free all (label "Free"), then "Exit" closes. Left soft "Again" (after freeing) = restart.
 * Red button / kill: the CSM onclose frees everything too.
 * Log (one line per milestone, file opened + closed per line): 4:\ramtest.log, else 0:\ramtest.log.
 */
#include <swilib.h>
#include <stdint.h>

#define APP_NAME   "RAM Test"
#define MAXBLK     600
#define BLK        (1u << 20)
#define TICK       5                    /* ~23 ms (1 tick = 4.615 ms) */
#define ALLOC_PER  2                    /* blocks allocated + checked per tick */
#define VERIFY_PER 4                    /* blocks re-verified per tick */
#define REDRAW_EVERY 4                  /* redraw every 4th tick while busy (~0.1 s) */

enum { ST_ALLOC, ST_VERIFY, ST_DONE, ST_FREED };
enum { C_NONE_, C_PEND, C_OK_, C_BAD };

static void *blk[MAXBLK];
static uint8_t cell[MAXBLK];
static int nblk, state, vpos, nbad, first_bad = -1, tail_kb, stop_why; /* stop_why: 0 NULL, 1 cap, 2 user */
static unsigned free_start, free_now, free_after, min_a, max_a;
static unsigned ticks;
static GBSTMR tmr;
static int timer_on;
static int gui_id;
static WSHDR *ws;
static const char *log_path;

/* ------------------------------------------------------------------------- log */

static void log_open(int truncate) {
	static const char *paths[2] = { "4:\\ramtest.log", "0:\\ramtest.log" };
	for (int i = 0; i < 2; i++) {
		uint32_t err;
		int fd = sys_open(paths[i], A_WriteOnly | A_Create | A_BIN | (truncate ? A_Truncate : A_Append), P_READ | P_WRITE, &err);
		if (fd >= 0) { sys_close(fd, &err); log_path = paths[i]; return; }
	}
	log_path = NULL;
}

static void log_line(const char *s) {
	if (!log_path) return;
	uint32_t err;
	int fd = sys_open(log_path, A_WriteOnly | A_Create | A_Append | A_BIN, P_READ | P_WRITE, &err);
	if (fd < 0) return;
	sys_write(fd, s, strlen(s), &err);
	sys_write(fd, "\r\n", 2, &err);
	sys_close(fd, &err);
}

/* bytes -> "123.4 MB" */
static char *mb(char *s, unsigned b) {
	sprintf(s, "%u.%u MB", b >> 20, ((b & 0xFFFFF) * 10u) >> 20);
	return s;
}

static unsigned free_ram(void) {
	int f = GetFreeRamAvail();
	return f < 0 ? 0 : (unsigned)f;
}

/* ------------------------------------------------------------------------- pattern */

static inline uint32_t pat(int k, uint32_t a, uint32_t i) {
	return ((uint32_t)k * 0x9E3779B1u) ^ (i * 0x01000193u) ^ (a + i * 4) ^ (i << 22);
}

static void __attribute__((noinline)) fill(int k, volatile uint32_t *p) {
	uint32_t a = (uint32_t)p;
	for (uint32_t i = 0; i < BLK / 4; i++) p[i] = pat(k, a, i);
}

/* returns -1 if OK, else the first bad word index; *got gets the bad value */
static int __attribute__((noinline)) check(int k, const volatile uint32_t *p, uint32_t *got) {
	uint32_t a = (uint32_t)p;
	for (uint32_t i = 0; i < BLK / 4; i++) {
		uint32_t v = p[i];
		if (v != pat(k, a, i)) { *got = v; return (int)i; }
	}
	return -1;
}

static void mark_bad(int k, int w, uint32_t got, const char *when) {
	char s[160];
	if (cell[k] != C_BAD) nbad++;
	cell[k] = C_BAD;
	if (first_bad < 0) first_bad = k;
	uint32_t a = (uint32_t)blk[k];
	sprintf(s, "CORRUPT (%s): block %d at %08X word %d (addr %08X): got %08X want %08X", when, k, a, w,
		a + (uint32_t)w * 4, got, pat(k, a, (uint32_t)w));
	log_line(s);
}

/* ------------------------------------------------------------------------- test steps */

static void free_all(const char *why) {
	char s[128], a[24], b[24];
	int n = 0;
	if (state == ST_ALLOC && nblk) {
		sprintf(s, "blocks %d, min addr %08X, max addr %08X (end %08X)", nblk, min_a, max_a, max_a + BLK);
		log_line(s);
	}
	for (int k = 0; k < MAXBLK; k++) if (blk[k]) { mfree(blk[k]); blk[k] = NULL; n++; }
	free_after = free_ram();
	state = ST_FREED;
	sprintf(s, "freed %d blocks (%s): GetFreeRamAvail %u = %s (start %s)", n, why, free_after, mb(a, free_after),
		mb(b, free_start));
	log_line(s);
}


/* ------------------------------------------------------------------------- pointer self-test
 * A string / path in the ELF heap must still be taken as a pointer by the firmware + ElfPack:
 * GetLangMesIntoWS(lgp_id = char*) and GetImgWidth/Height(picture = path char*). */
static const unsigned char png3x2[] = { 0x89,0x50,0x4e,0x47,0x0d,0x0a,0x1a,0x0a,0x00,0x00,0x00,0x0d,0x49,0x48,0x44,0x52,0x00,0x00,0x00,0x03,0x00,0x00,0x00,0x02,0x08,0x02,0x00,0x00,0x00,0x12,0x16,0xf1,0x4d,0x00,0x00,0x00,0x10,0x49,0x44,0x41,0x54,0x78,0x9c,0x63,0xf8,0xcf,0xc0,0x00,0x41,0x0c,0x70,0x16,0x00,0x41,0xd2,0x05,0xfb,0x87,0xf0,0xb9,0x48,0x00,0x00,0x00,0x00,0x49,0x45,0x4e,0x44,0xae,0x42,0x60,0x82 };
static char selftest_txt[24];
static void ptr_selftest(void) {
	char s[160];
	uint32_t err;
	char *p = malloc(64);
	if (!p) { log_line("selftest: malloc(64) = NULL"); return; }
	strcpy(p, "ramtest LGP string");
	WSHDR *w = AllocWS(64);
	GetLangMesIntoWS((int)p, w);
	int n = wstrlen(w);
	int ok1 = n == 18 && w->wsbody[1] == 'r' && w->wsbody[18] == 'g';
	sprintf(s, "selftest LGP id = string pointer %08X: len %d %s", (unsigned)p, n, ok1 ? "OK" : "FAIL");
	log_line(s);
	FreeWS(w);
	int ok2 = -1;
	strcpy(p, log_path && log_path[0] == '0' ? "0:\\ramtest.png" : "4:\\ramtest.png");
	int fd = sys_open(p, A_WriteOnly | A_Create | A_Truncate | A_BIN, P_READ | P_WRITE, &err);
	if (fd >= 0) {
		sys_write(fd, png3x2, sizeof png3x2, &err);
		sys_close(fd, &err);
		int iw = GetImgWidth((int)p), ih = GetImgHeight((int)p);
		ok2 = iw == 3 && ih == 2;
		sprintf(s, "selftest picture = path pointer %08X (%s): %dx%d %s", (unsigned)p, p, iw, ih, ok2 ? "OK" : "FAIL");
		log_line(s);
	}
	mfree(p);
	strcpy(selftest_txt, ok1 && ok2 == 1 ? "ptr test OK" : ok1 ? (ok2 < 0 ? "ptr test LGP OK" : "ptr test IMG FAIL") : "ptr test LGP FAIL");
}


/* ------------------------------------------------------------------------- one big block
 * malloc of 16/64/128 MB and of the largest single block (binary search, 64 KB steps), each filled + verified
 * in 1 MB chunks and freed again (synchronous: a few seconds at most). */
static char big_txt[24];
static int big_fill_check(char *p, uint32_t n) {
	uint32_t got, nch = n / BLK;
	for (uint32_t c = 0; c < nch; c++) fill(1000 + (int)c, (volatile uint32_t *)(p + c * BLK));
	for (uint32_t c = 0; c < nch; c++)
		if (check(1000 + (int)c, (const volatile uint32_t *)(p + c * BLK), &got) >= 0) return (int)c;
	return -1;
}
static void big_test(void) {
	char s[160], a[24];
	static const uint32_t szmb[3] = { 16, 64, 128 };
	for (int i = 0; i < 3; i++) {
		char *p = malloc(szmb[i] << 20);
		int bad = p ? big_fill_check(p, szmb[i] << 20) : -2;
		sprintf(s, "big block malloc(%u MB) = %08X: %s", szmb[i], (unsigned)p, bad == -2 ? "NULL" : bad < 0 ? "filled+verified OK" : "CORRUPT");
		log_line(s);
		if (p) mfree(p);
	}
	uint32_t lo = 0, hi = free_ram() + BLK;
	while (hi - lo > 0x10000) {
		uint32_t mid = (lo + (hi - lo) / 2) & ~0xFFFFu;
		if (mid <= lo) break;
		char *p = malloc(mid);
		if (p) { lo = mid; mfree(p); } else hi = mid;
	}
	char *p = lo ? malloc(lo) : NULL;
	int bad = p ? big_fill_check(p, lo & ~(BLK - 1)) : -2;
	sprintf(s, "largest single block: malloc(%u) = %s at %08X, %s (GetFreeRamAvail before %u)", lo, mb(a, lo), (unsigned)p,
	        bad == -2 ? "NULL" : bad < 0 ? "filled+verified OK" : "CORRUPT", free_ram());
	log_line(s);
	if (p) mfree(p);
	sprintf(big_txt, "1blk %uM %s", lo >> 20, bad == -1 ? "OK" : "BAD");
}

static void start_test(int truncate) {
	char s[128], a[24];
	for (int k = 0; k < MAXBLK; k++) { blk[k] = NULL; cell[k] = C_NONE_; }
	nblk = vpos = nbad = tail_kb = stop_why = 0;
	first_bad = -1;
	min_a = 0xFFFFFFFFu;
	max_a = 0;
	log_open(truncate);
	free_start = free_now = free_ram();
	log_line("--- ramtest start: 1 MB blocks, firmware malloc ---");
	sprintf(s, "start GetFreeRamAvail %u = %s", free_start, mb(a, free_start));
	log_line(s);
	ptr_selftest();
	big_test();
	free_start = free_now = free_ram();
	state = ST_ALLOC;
}

static void alloc_failed(void) {
	char s[160], a[24];
	free_now = free_ram();
	if (stop_why)
		sprintf(s, "stop: cap of %d blocks reached at %d MB, GetFreeRamAvail %u = %s", MAXBLK, nblk, free_now, mb(a, free_now));
	else
		sprintf(s, "stop: malloc(1MB) = NULL at block %d (%d MB allocated), GetFreeRamAvail %u = %s", nblk, nblk,
			free_now, mb(a, free_now));
	log_line(s);
	if (!stop_why) {                    /* the tail: largest smaller block that still comes, freed at once */
		static const unsigned kb[] = { 768, 512, 256, 128, 64, 16, 4, 1 };
		for (unsigned i = 0; i < sizeof kb / sizeof kb[0]; i++) {
			void *p = malloc(kb[i] << 10);
			sprintf(s, "tail: malloc(%u KB) = %08X", kb[i], (unsigned)p);
			log_line(s);
			if (p) { mfree(p); tail_kb = (int)kb[i]; break; }
		}
	}
	sprintf(s, "blocks %d, min addr %08X, max addr %08X (end %08X)", nblk, nblk ? min_a : 0, max_a,
		nblk ? max_a + BLK : 0);
	log_line(s);
	state = ST_VERIFY;
	vpos = 0;
}

static void alloc_step(void) {
	char s[128], a[24];
	for (int n = 0; n < ALLOC_PER && state == ST_ALLOC; n++) {
		if (nblk >= MAXBLK) { stop_why = 1; alloc_failed(); return; }
		void *p = malloc(BLK);
		if (!p) { stop_why = 0; alloc_failed(); return; }
		int k = nblk++;
		blk[k] = p;
		cell[k] = C_PEND;
		uint32_t ua = (uint32_t)p;
		if (ua < min_a) min_a = ua;
		if (ua > max_a) max_a = ua;
		fill(k, (volatile uint32_t *)p);
		uint32_t got;
		int w = check(k, (const volatile uint32_t *)p, &got);
		if (w >= 0) mark_bad(k, w, got, "readback");
		if ((nblk & 15) == 0) {
			free_now = free_ram();
			sprintf(s, "progress: %d MB, GetFreeRamAvail %u = %s, last block %08X", nblk, free_now, mb(a, free_now), ua);
			log_line(s);
		}
	}
	free_now = free_ram();
}

static void log_addresses(void) {                    /* all block addresses, 8 per line */
	char s[128];
	for (int k = 0; k < nblk; k += 8) {
		int n = sprintf(s, "addr %3d:", k);
		for (int j = k; j < k + 8 && j < nblk; j++) n += sprintf(s + n, " %08X", (unsigned)blk[j]);
		log_line(s);
	}
}

static void verify_step(void) {
	char s[160];
	for (int n = 0; n < VERIFY_PER && vpos < nblk; n++, vpos++) {
		int k = vpos;
		if (!blk[k]) continue;
		uint32_t got;
		int w = check(k, (const volatile uint32_t *)blk[k], &got);
		if (w >= 0) mark_bad(k, w, got, "verify");
		else if (cell[k] != C_BAD) cell[k] = C_OK_;
	}
	if (vpos < nblk) return;
	state = ST_DONE;
	if (nbad) sprintf(s, "verify: %d OK, %d corrupt, first corrupt block %d at %08X", nblk - nbad, nbad, first_bad,
		(unsigned)blk[first_bad]);
	else sprintf(s, "verify: %d OK, 0 corrupt", nblk);
	log_line(s);
	log_addresses();
}

static void Tick(GBSTMR *t) {
	(void)t;
	timer_on = 0;
	if (state == ST_ALLOC) alloc_step();
	else if (state == ST_VERIFY) verify_step();
	ticks++;
	int busy = state == ST_ALLOC || state == ST_VERIFY;
	if (gui_id && IsGuiOnTop(gui_id) && (!busy || (ticks % REDRAW_EVERY) == 0)) DirectRedrawGUI_ID(gui_id);
	if (busy) { GBS_StartTimerProc(&tmr, TICK, Tick); timer_on = 1; }
}

static void timer_start(void) {
	if (timer_on) GBS_DelTimer(&tmr);
	GBS_StartTimerProc(&tmr, TICK, Tick);
	timer_on = 1;
}

static void timer_stop(void) {
	if (timer_on) GBS_DelTimer(&tmr);
	timer_on = 0;
}

/* ------------------------------------------------------------------------- drawing */

static const char C_BG[4] = { 0x10, 0x10, 0x14, 0x64 };
static const char C_BAR[4] = { 0x28, 0x28, 0x30, 0x64 };
static const char C_FG[4] = { 0xE8, 0xE8, 0xE8, 0x64 };
static const char C_DIM[4] = { 0x90, 0x90, 0x90, 0x64 };
static const char C_GREY[4] = { 0x50, 0x50, 0x58, 0x64 };
static const char C_OK[4] = { 0x20, 0xC0, 0x40, 0x64 };
static const char C_ERR[4] = { 0xE0, 0x20, 0x20, 0x64 };
static const char C_WARN[4] = { 0xE0, 0xC0, 0x20, 0x64 };
static const char C_NONE[4] = { 0, 0, 0, 0 };

static const char *cell_col(int c) {
	return c == C_OK_ ? C_OK : c == C_BAD ? C_ERR : c == C_PEND ? C_WARN : C_GREY;
}

static void text(const char *s, int x1, int y1, int x2, int y2, int font, int align, const char *col) {
	wsprintf(ws, "%t", s);
	DrawString(ws, x1, y1, x2, y2, font, align | TEXT_NOFORMAT, col, C_NONE);
}

/* grid of MAXBLK cells: runs of equal colour per row as one rectangle, then the 1 px gaps on top */
static void draw_grid(int x0, int y0, int cols, int cs) {
	int rows = (MAXBLK + cols - 1) / cols;
	for (int r = 0; r < rows; r++) {
		int c = 0;
		while (c < cols && r * cols + c < MAXBLK) {
			int k = r * cols + c, col = cell[k], e = c + 1;
			while (e < cols && r * cols + e < MAXBLK && cell[r * cols + e] == col) e++;
			const char *p = cell_col(col);
			DrawRectangle(x0 + c * cs, y0 + r * cs, x0 + e * cs - 1, y0 + r * cs + cs - 1, 0, p, p);
			c = e;
		}
	}
	for (int c = 1; c <= cols; c++)
		DrawRectangle(x0 + c * cs - 1, y0, x0 + c * cs - 1, y0 + rows * cs - 1, 0, C_BG, C_BG);
	for (int r = 1; r <= rows; r++)
		DrawRectangle(x0, y0 + r * cs - 1, x0 + cols * cs - 1, y0 + r * cs - 1, 0, C_BG, C_BG);
}

static void gui_onredraw(GUI *data) {
	(void)data;
	const int W = ScreenW(), H = ScreenH();
	const int fs = FONT_SMALL, fm = FONT_MEDIUM_BOLD;
	const int hs = GetFontYSIZE(fs), hm = GetFontYSIZE(fm), lh = hs + 2;
	const int top = YDISP, bottom = H - (hm + 6), nlines = 5;
	const int text_y = bottom - nlines * lh - 2;
	char s[96], a[24], b[24];

	DrawRectangle(0, top, W - 1, H - 1, 0, C_BG, C_BG);
	/* the largest cell size that fits MAXBLK cells above the text */
	int gh = text_y - top - 4, cs = 12, cols = W / cs;
	while (cs > 3) {
		cols = (W - 4) / cs;
		if ((MAXBLK + cols - 1) / cols * cs <= gh) break;
		cs--;
	}
	cols = (W - 4) / cs;
	draw_grid((W - cols * cs) / 2 + 1, top + 3, cols, cs);

	int y = text_y;
	sprintf(s, "Alloc %d MB", nblk);
	if (tail_kb) sprintf(s + strlen(s), " +%dK", tail_kb);
	text(s, 4, y, W - 4, y + lh, fs, TEXT_ALIGNLEFT, C_FG); y += lh;
	unsigned f = state == ST_FREED ? free_after : free_now;
	sprintf(s, "Free %s", mb(a, f));
	text(s, 4, y, W - 4, y + lh, fs, TEXT_ALIGNLEFT, C_FG); y += lh;
	const char *col = C_FG;
	if (state == ST_ALLOC) { strcpy(s, "allocating..."); col = C_WARN; }
	else if (stop_why == 1) sprintf(s, "stop: cap %d", MAXBLK);
	else if (stop_why == 2) sprintf(s, "stop: user %d MB", nblk);
	else sprintf(s, "stop: NULL @%d MB", nblk);
	text(s, 4, y, W - 4, y + lh, fs, TEXT_ALIGNLEFT, col); y += lh;
	col = nbad ? C_ERR : C_OK;
	if (state == ST_ALLOC) { strcpy(s, nbad ? "" : "read OK"); if (nbad) sprintf(s, "%d corrupted", nbad); }
	else if (state == ST_VERIFY) { sprintf(s, "verify %d/%d", vpos, nblk); col = C_WARN; }
	else if (nbad) sprintf(s, "%d BAD (#%d)", nbad, first_bad);
	else if (vpos < nblk) { sprintf(s, "verify %d/%d", vpos, nblk); col = C_WARN; }
	else sprintf(s, "all %d OK", nblk);
	text(s, 4, y, W - 4, y + lh, fs, TEXT_ALIGNLEFT, col); y += lh;
	if (state == ST_FREED) { sprintf(s, "start %s", mb(b, free_start)); col = C_FG; }
	else if (nblk) { sprintf(s, "%08X-%08X", min_a, max_a + BLK); col = C_DIM; }
	else { sprintf(s, "%s %s", selftest_txt[0] == 'p' && !strcmp(selftest_txt, "ptr test OK") ? "ptr OK" : "ptr FAIL", big_txt); col = C_DIM; }
	text(s, 4, y, W - 4, y + lh, fs, TEXT_ALIGNLEFT, col);

	DrawRectangle(0, bottom, W - 1, H - 1, 0, C_BAR, C_BAR);
	text(state == ST_FREED ? "Again" : "", 6, bottom + 3, W / 2, H - 1, fm, TEXT_ALIGNLEFT, C_FG);
	text(state == ST_FREED ? "Exit" : "Free", W / 2, bottom + 3, W - 7, H - 1, fm, TEXT_ALIGNRIGHT, C_FG);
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
	if (k == RIGHT_SOFT) {
		if (state == ST_FREED) return 1;                 /* close */
		timer_stop();
		if (state == ST_ALLOC) { stop_why = 2; log_line("stopped by the user while allocating"); }
		else if (state == ST_VERIFY) log_line("stopped by the user while verifying");
		free_all("right soft");
	} else if (k == LEFT_SOFT && state == ST_FREED) {
		log_line("--- again ---");
		start_test(0);
		timer_start();
	} else if (k == RED_BUTTON) return 1;                /* onclose frees */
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
	start_test(1);                                       /* before the GUI: the GUI must not change the start value */
	StoreXYWHtoRECT(&gui_rect, 0, YDISP, ScreenW(), ScreenH() - YDISP);
	GUI *gui = malloc(sizeof(GUI));
	if (!gui) { csm->csm.state = CSM_STATE_CLOSED; return; }
	zeromem(gui, sizeof(GUI));
	gui->canvas = &gui_rect;
	gui->methods = &gui_methods;
	gui->item_ll.data_mfree = mfree_adr();
	csm->gui_id = gui_id = CreateGUI(gui);
	timer_start();
}

static void maincsm_onclose(CSM_RAM *csm) {
	timer_stop();
	if (state != ST_FREED) free_all("exit");
	log_line("--- ramtest exit ---");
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
