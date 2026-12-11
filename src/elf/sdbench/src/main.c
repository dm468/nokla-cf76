/*
 * SD Bench - memory card (4:\) / phone memory (0:\) speed test for the Siemens EL71 sw45 (ELKA, ElfLoader 3).
 *
 * Start screen: pick the drive (4:\ card, 0:\ phone memory or both), Start / Exit.
 * Per drive it creates its own folder X:\sdbench.tmp, writes a 4 MB test file there, runs the tests and deletes
 * the file and the folder again (also on Stop, on an error and on exit). Tests in this order:
 *   W 512, W 4K, W 16K, W 64K   sequential writes (open + truncate, writes, close; close counts)
 *   R 512, R 4K, R 16K, R 64K   sequential reads of the file that W 64K wrote
 *   Rnd R 4K, Rnd W 4K          random 4K-aligned reads / overwrites (seek + read/write)
 *   Small W / R / D             100 files of 4 KB: create+write+close / open+read+close / unlink
 * The sequential reads are compared with what W 64K wrote ("Verify: OK" / "N bad blocks").
 * Each test stops at its size or after 10 s of measured time ("*" in the results, also for a stopped test).
 * Work runs in ~100 ms slices from a GBS timer in the MMI: the phone stays responsive, keys still work.
 * Time = STM hardware timer. Results: screen (scrolls) + appended to 4:\ZBin\sdbench.txt / 0:\Misc\sdbench.txt.
 * Keys: start screen - up/down drive, left soft / OK = Start, right soft / red = Exit;
 *       running - right soft = Stop (keeps what was measured), red = stop and exit;
 *       results - up/down scroll (left/right a page), left soft = Back, right soft / red = Exit.
 */
#include <swilib.h>
#include <pmb887x.h>
#include <stdint.h>
#include "build_id.h"

#define APP_NAME    "SD Bench"
#define FILE_SIZE   (4u << 20)
#define CAP_MS      10000u
#define SLICE_MS    100u
#define BUF_SIZE    (64u << 10)
#define NSMALL      100
#define MIN_FREE    (FILE_SIZE + (1u << 20))   /* else the file is smaller: free space - 1 MB */
#define MIN_FILE    (1u << 20)

typedef struct { const char *name; uint32_t blk; uint32_t total; uint8_t kind; } TEST;
enum { K_WSEQ, K_RSEQ, K_RRND, K_WRND, K_SMW, K_SMR, K_SMD };

static const TEST tests[] = {
	{ "W 512",    512,   256u << 10, K_WSEQ },
	{ "W 4K",     4096,  2u << 20,   K_WSEQ },
	{ "W 16K",    16384, FILE_SIZE,  K_WSEQ },
	{ "W 64K",    65536, FILE_SIZE,  K_WSEQ },	/* leaves the 4 MB file for the reads */
	{ "R 512",    512,   1u << 20,   K_RSEQ },
	{ "R 4K",     4096,  FILE_SIZE,  K_RSEQ },
	{ "R 16K",    16384, FILE_SIZE,  K_RSEQ },
	{ "R 64K",    65536, FILE_SIZE,  K_RSEQ },
	{ "Rnd R 4K", 4096,  200,        K_RRND },	/* total = number of operations */
	{ "Rnd W 4K", 4096,  100,        K_WRND },
	{ "Small W",  4096,  NSMALL,     K_SMW },
	{ "Small R",  4096,  NSMALL,     K_SMR },
	{ "Small D",  4096,  NSMALL,     K_SMD },
};
#define NTESTS (int)(sizeof(tests) / sizeof(tests[0]))

typedef struct { uint32_t bytes, ops, ticks; uint8_t cut, ran; } RES;

/* one tested drive */
typedef struct {
	int drive;                   /* 4 or 0 */
	RES res[NTESTS];
	int ntests;                  /* tests with a result (finished or stopped) */
	uint32_t bad_blocks, bad_pos;
	int bad_test;
	int reads_ran;
	uint32_t total_ms;
	uint32_t fbytes;             /* test file size: 4 MB, less when the drive is nearly full */
	char err[48];                /* error, "Stopped" or "Not tested" */
	char log[32];                /* where the results went ("" = could not write) */
} DRV;

enum { S_MENU, S_RUN, S_DONE };
static int state = S_MENU;
static int sel;                      /* 0: 4:\, 1: 0:\, 2: both */
static DRV drv[2];
static int ndrv, di;                 /* drives to test, the one running */
static int cur;                      /* test running on drv[di] */
static int stop_req;
static char menu_msg[40];

static GBSTMR tmr[2];                /* alternating: never re-armed from inside its own callback */
static int tcur;
static uint32_t tps;                 /* STM ticks per second */
static uint8_t *buf_raw, *buf;       /* 32-byte aligned (the card driver DMAs straight into aligned buffers) */
static uint8_t *rbuf_raw, *rbuf;     /* reads go here and are compared with buf (what was written) */
static DRV *Cur(void) { return &drv[di]; }
static int fd = -1;
static uint32_t pos, rnd = 12345, drv_t0;
static uint32_t fsize = FILE_SIZE;   /* what W 64K left (less when its 10 s cap hit) */
static int gui_id, scroll;

#ifdef SDB_EMU   /* elfloader3-linux: no STM */
static inline uint32_t now(void) { return GetSessionAge(); }
#else
static inline uint32_t now(void) { return STM_TIM0; }
#endif
static DRV *Cur(void);
/* bytes (sequential) or operations (the rest) test i runs: the sequential ones at most the test file */
static uint32_t Total(int i) {
	uint32_t t = tests[i].total;
	if (tests[i].kind <= K_RSEQ && t > Cur()->fbytes) t = Cur()->fbytes;
	return t;
}
static uint32_t ms(uint32_t ticks) { return (uint32_t)((uint64_t)ticks * 1000 / tps); }
/* GetSessionAge: ~4.615 ms ticks (217/s); the STM wraps after 165 s, too short for a whole drive */
static uint32_t age_ms(uint32_t a0) { return (uint32_t)((uint64_t)(GetSessionAge() - a0) * 1000 / 217); }
static uint32_t rand32(void) { rnd = rnd * 1103515245u + 12345u; return rnd >> 8; }

/* ------------------------------------------------------------------------- paths */

static void dir_path(char *p, int d)  { sprintf(p, "%d:\\sdbench.tmp", d); }
static void file_path(char *p, int d) { sprintf(p, "%d:\\sdbench.tmp\\test.bin", d); }
static void small_path(char *p, int d, unsigned i) { sprintf(p, "%d:\\sdbench.tmp\\f%03u.bin", d, i); }
static void log_dir(char *p, int d)   { strcpy(p, d == 4 ? "4:\\ZBin" : "0:\\Misc"); }
static void log_path(char *p, int d)  { strcpy(p, d == 4 ? "4:\\ZBin\\sdbench.txt" : "0:\\Misc\\sdbench.txt"); }

static uint32_t drive_free(int d, uint32_t *err) {
	*err = 0;
	return (uint32_t)GetFreeFlexSpace(d, err);
}

static int drive_ok(int d) {
	uint32_t err;
	drive_free(d, &err);
	return err == 0;
}

/* ------------------------------------------------------------------------- formatting */

/* "812 KB/s", "9.4 MB/s", "146 MB/s" */
static void speed_text(char *s, uint32_t bytes, uint32_t t_ms) {
	uint32_t kbs = t_ms ? (uint32_t)((uint64_t)bytes * 1000 / 1024 / t_ms) : 0;
	if (kbs < 1000) sprintf(s, "%u KB/s", (unsigned)kbs);
	else if (kbs < 100 * 1024) sprintf(s, "%u.%u MB/s", (unsigned)(kbs / 1024), (unsigned)(kbs % 1024 * 10 / 1024));
	else sprintf(s, "%u MB/s", (unsigned)(kbs / 1024));
}

static uint32_t ops_s(const RES *r) {
	uint32_t t = ms(r->ticks);
	return t ? (uint32_t)((uint64_t)r->ops * 1000 / t) : 0;
}

/* a result's speed column and ops column ("" for the sequential tests) */
static void res_cols(int i, const RES *r, char *spd, char *ops) {
	speed_text(spd, r->bytes, ms(r->ticks));
	if (r->cut) strcat(spd, "*");
	ops[0] = 0;
	if (tests[i].kind >= K_RRND) sprintf(ops, "%u ops/s", (unsigned)ops_s(r));
}

static void verify_text(char *s, const DRV *d) {
	if (!d->bad_blocks) strcpy(s, "Verify: OK");
	else sprintf(s, "Verify: %u bad block%s (%s)", (unsigned)d->bad_blocks, d->bad_blocks == 1 ? "" : "s",
		tests[d->bad_test].name);
}

static void time_text(char *s, uint32_t t_ms) {
	if (t_ms < 60000) sprintf(s, "%u.%u s", (unsigned)(t_ms / 1000), (unsigned)(t_ms % 1000 / 100));
	else sprintf(s, "%u min %u s", (unsigned)(t_ms / 60000), (unsigned)(t_ms % 60000 / 1000));
}

static const char *drive_name(int d) { return d == 4 ? "4:\\ Memory card" : "0:\\ Phone memory"; }

static int any_cut(const DRV *d) {
	for (int i = 0; i < NTESTS; i++) if (d->res[i].cut) return 1;
	return 0;
}

/* ------------------------------------------------------------------------- the test run */

static void CloseFile(void) {
	uint32_t err;
	if (fd >= 0) sys_close(fd, &err);
	fd = -1;
}

/* the test file, the small files and the folder: whatever is there */
static void Cleanup(int d) {
	uint32_t err;
	char p[40];
	CloseFile();
	file_path(p, d);
	sys_unlink(p, &err);
	for (unsigned i = 0; i < NSMALL; i++) { small_path(p, d, i); sys_unlink(p, &err); }
	dir_path(p, d);
	sys_rmdir(p, &err);
}

static void LogDrive(DRV *d) {
	uint32_t err;
	char p[40], line[112], spd[20], ops[16], s[48];
	TDate dt; TTime tm;
	log_dir(p, d->drive);
	if (!isdir(p, &err)) sys_mkdir(p, &err);
	log_path(p, d->drive);
	int f = sys_open(p, A_WriteOnly | A_Create | A_Append | A_BIN, P_READ | P_WRITE, &err);
	if (f < 0) { d->log[0] = 0; return; }
	strcpy(d->log, p);
#define PUT(...) do { int n_ = snprintf(line, sizeof(line), __VA_ARGS__); sys_write(f, line, n_, &err); } while (0)
	GetDateTime(&dt, &tm);
	PUT("\r\n%s %s  %04u-%02u-%02u %02u:%02u  %s\r\n", APP_NAME, SDB_BUILD_TAG, (unsigned)dt.year,
		(unsigned)dt.month, (unsigned)dt.day, (unsigned)tm.hour, (unsigned)tm.min, drive_name(d->drive));
	PUT("%-10s %12s %12s\r\n", "Test", "Speed", "Ops");
	for (int i = 0; i < NTESTS; i++) {
		const RES *r = &d->res[i];
		if (!r->ran) continue;
		res_cols(i, r, spd, ops);
		PUT("%-10s %12s %12s   (%u B, %u ops, %u ms)\r\n", tests[i].name, spd, ops, (unsigned)r->bytes,
			(unsigned)r->ops, (unsigned)ms(r->ticks));
	}
	if (d->reads_ran) {
		verify_text(s, d);
		if (d->bad_blocks) PUT("%s, first at %u\r\n", s, (unsigned)d->bad_pos);
		else PUT("%s\r\n", s);
	}
	if (d->fbytes < FILE_SIZE) PUT("Test file %u KB only (low free space)\r\n", (unsigned)(d->fbytes >> 10));
	if (d->err[0]) PUT("%s\r\n", d->err);
	time_text(s, d->total_ms);
	PUT("Total time %s\r\n", s);
	if (any_cut(d)) PUT("* partial: %u s limit or Stop\r\n", CAP_MS / 1000);
#undef PUT
	sys_close(f, &err);
}

/* one test's setup; returns 0 when the test cannot start */
static int Begin(int i) {
	uint32_t err;
	char p[40];
	const TEST *t = &tests[i];
	int d = drv[di].drive;
	pos = 0;
	if (t->kind >= K_SMW) return 1;
	file_path(p, d);
	if (t->kind == K_WSEQ)
		fd = sys_open(p, A_WriteOnly | A_Create | A_Truncate | A_BIN, P_READ | P_WRITE, &err);
	else if (t->kind == K_WRND)
		fd = sys_open(p, A_ReadWrite | A_BIN, P_READ | P_WRITE, &err);
	else
		fd = sys_open(p, A_ReadOnly | A_BIN, 0, &err);
	if (fd < 0) { snprintf(drv[di].err, sizeof(drv[di].err), "Error: %s: open, err %u", t->name, (unsigned)err); return 0; }
	return 1;
}

/* one operation of test i; returns 1 when the test is over (or failed: err set) */
static int Op(int i) {
	const TEST *t = &tests[i];
	DRV *dv = &drv[di];
	RES *r = &dv->res[i];
	uint32_t err = 0, err2 = 0;
	int n;
	char p[40];
#define FAIL(what) do { snprintf(dv->err, sizeof(dv->err), "Error: %s: %s, err %u", t->name, what, (unsigned)err); return 1; } while (0)
	switch (t->kind) {
	case K_WSEQ:
		n = sys_write(fd, buf, t->blk, &err);
		if (n != (int)t->blk) FAIL("write");
		r->bytes += n; r->ops++;
		return r->bytes >= Total(i);
	case K_RSEQ:
		if (pos + t->blk > fsize) {
			pos = 0;
			sys_lseek(fd, 0, S_SET, &err, &err2);
		}
		n = sys_read(fd, rbuf, t->blk, &err);
		if (n != (int)t->blk) FAIL("read");
		if (memcmp(rbuf, buf + (pos & 0xFFFFu), t->blk)) {   /* file = buf repeated (W 64K) */
			if (!dv->bad_blocks++) { dv->bad_test = i; dv->bad_pos = pos; }
		}
		pos += n; r->bytes += n; r->ops++;
		return r->bytes >= Total(i);
	case K_RRND:
	case K_WRND: {
		uint32_t off = (rand32() % (fsize / t->blk)) * t->blk;
		if (sys_lseek(fd, off, S_SET, &err, &err2) < 0) FAIL("seek");
		n = t->kind == K_RRND ? sys_read(fd, rbuf, t->blk, &err) : sys_write(fd, buf, t->blk, &err);
		if (n != (int)t->blk) FAIL(t->kind == K_RRND ? "read" : "write");
		r->bytes += n; r->ops++;
		return r->ops >= t->total;
	}
	default: {   /* small files */
		small_path(p, dv->drive, (unsigned)r->ops);
		if (t->kind == K_SMD) { if (sys_unlink(p, &err) < 0) FAIL("delete"); }
		else {
			int f = t->kind == K_SMW ? sys_open(p, A_WriteOnly | A_Create | A_Truncate | A_BIN, P_READ | P_WRITE, &err)
			                         : sys_open(p, A_ReadOnly | A_BIN, 0, &err);
			if (f < 0) FAIL("open");
			n = t->kind == K_SMW ? sys_write(f, buf, 4096, &err) : sys_read(f, rbuf, 4096, &err);
			sys_close(f, &err2);
			if (n != 4096) FAIL(t->kind == K_SMW ? "write" : "read");
		}
		r->bytes += 4096; r->ops++;
		return r->ops >= t->total;
	}
	}
#undef FAIL
}

static void Redraw(void) {
	if (gui_id && IsGuiOnTop(gui_id)) DirectRedrawGUI_ID(gui_id);
}

static void Step(GBSTMR *unused);

static void Next(void) {
	tcur ^= 1;
	GBS_StartTimerProc(&tmr[tcur], 1, Step);
}

static void StopTimers(void) {
	GBS_DelTimer(&tmr[0]);
	GBS_DelTimer(&tmr[1]);
}

/* starts drv[di]; returns 0 when it cannot (reason in its err) */
static int StartDrive(void) {
	DRV *d = &drv[di];
	uint32_t err;
	char p[40];
	drv_t0 = GetSessionAge();
	cur = 0;
	fsize = FILE_SIZE;
	Cleanup(d->drive);   /* leftovers of an interrupted run */
	uint32_t fr = drive_free(d->drive, &err);
	if (err) { strcpy(d->err, "Drive not available"); return 0; }
	d->fbytes = fr >= MIN_FREE ? FILE_SIZE : (fr - (1u << 20)) & ~0xFFFFu;
	fsize = d->fbytes;
	if (fr < MIN_FILE + (1u << 20)) {
		snprintf(d->err, sizeof(d->err), "Not enough space: %u KB free, 2 MB needed", (unsigned)(fr >> 10));
		return 0;
	}
	dir_path(p, d->drive);
	if (!isdir(p, &err)) sys_mkdir(p, &err);
	if (!isdir(p, &err)) { snprintf(d->err, sizeof(d->err), "Error: cannot create %s", p); return 0; }
	return Begin(0);
}

/* the drive is over (done, stopped or failed): clean up, log, next drive or results */
static void EndDrive(void) {
	DRV *d = &drv[di];
	Cleanup(d->drive);
	d->total_ms = age_ms(drv_t0);
	if (stop_req && !d->err[0]) strcpy(d->err, "Stopped");
	if (d->ntests) LogDrive(d);
	while (++di < ndrv) {
		if (stop_req) { strcpy(drv[di].err, "Not tested"); continue; }
		if (StartDrive()) return;
		Cleanup(drv[di].drive);
	}
	di = ndrv - 1;
	state = S_DONE;
	scroll = 0;
}

static void Step(GBSTMR *unused) {
	(void)unused;
	if (state != S_RUN) return;
	DRV *d = &drv[di];
	if (stop_req) {
		RES *r = &d->res[cur];
		if (cur < NTESTS && r->ops && !r->ran) {      /* the test that was running: partial */
			r->ran = r->cut = 1;
			d->ntests++;
			if (tests[cur].kind == K_RSEQ) d->reads_ran = 1;
		}
		EndDrive();
		Redraw();
		return;
	}
	const TEST *t = &tests[cur];
	RES *r = &d->res[cur];
	uint32_t start = now(), t1;
	int over;
	do {
		over = Op(cur);
		t1 = now();
	} while (!over && t1 - start < tps / 1000 * SLICE_MS);
	if (over) CloseFile();     /* close (flush) is part of the test */
	t1 = now();
	r->ticks += t1 - start;
	if (!d->err[0] && !over && ms(r->ticks) >= CAP_MS) {
		CloseFile();
		r->cut = 1;
		over = 1;
	}
	if (d->err[0]) {           /* failed: the drive is over */
		EndDrive();
	} else if (over) {
		r->ran = 1;
		d->ntests++;
		if (t->kind == K_RSEQ) d->reads_ran = 1;
		if (t->kind == K_WSEQ && t->blk == 65536) {
			fsize = r->bytes & ~0xFFFFu;
			if (fsize < (256u << 10)) snprintf(d->err, sizeof(d->err), "Error: test file only %u B", (unsigned)fsize);
		}
		if (d->err[0] || ++cur >= NTESTS || !Begin(cur)) EndDrive();
	}
	static unsigned steps;
	if (++steps % 3 == 0 || over || state != S_RUN) Redraw();
	if (state == S_RUN) Next();
}

static void StartRun(void) {
	zeromem(drv, sizeof(drv));
	ndrv = 0;
	if (sel != 1) drv[ndrv++].drive = 4;
	if (sel != 0) drv[ndrv++].drive = 0;
	for (int i = 0; i < ndrv; i++) drv[i].bad_test = -1;
	for (uint32_t i = 0; i < BUF_SIZE; i++) buf[i] = (uint8_t)(i * 7 + (i >> 9));
	di = 0;
	stop_req = 0;
	scroll = 0;
	state = S_RUN;
	if (StartDrive()) { Next(); return; }
	Cleanup(drv[0].drive);
	while (++di < ndrv) {
		if (StartDrive()) { Next(); return; }
		Cleanup(drv[di].drive);
	}
	di = ndrv - 1;
	state = S_DONE;
}

/* ------------------------------------------------------------------------- screen */

/* theme colours (the .col palette) */
#define COL_FG      100
#define COL_BG      101
#define COL_HDR_FG  102
#define COL_HDR_BG  103
#define COL_SEL_FG  115
#define COL_SEL_BG  116
#define COL_LIGHT   122
#define COL_SB_SLD  127
#define COL_SB      128
#define COL_PRG_BG  138
#define COL_PRG_FG  139
#define COL_PRG_BRD 140
static const char *pal(int i) { return GetPaletteAdrByColorIndex(i); }
static const char C_ERR[4] = { 0xD0, 0x10, 0x10, 0x64 };
static const char C_OK[4] = { 0x10, 0x90, 0x30, 0x64 };
static const char C_GREY[4] = { 0x98, 0x98, 0x98, 0x64 };
static const char C_NONE[4] = { 0, 0, 0, 0 };

/* the body is a list of rows: plain text or a result (name / speed / ops) */
enum { R_TEXT, R_HEAD, R_RES, R_OPS, R_SEL, R_ITEM };
typedef struct { uint8_t kind; const char *col; char a[48], b[20], c[16]; } ROW;
#define MAXROWS 48
static ROW rows[MAXROWS];
static int nrows;
static WSHDR *ws;

static int text_w(const char *s, int font) {
	wsprintf(ws, "%t", s);
	return Get_WS_width(ws, font);
}

static ROW *row(int kind, const char *col, const char *a) {
	ROW *r = &rows[nrows < MAXROWS ? nrows++ : MAXROWS - 1];
	r->kind = kind; r->col = col;
	strncpy(r->a, a, sizeof(r->a) - 1); r->a[sizeof(r->a) - 1] = 0;
	r->b[0] = r->c[0] = 0;
	return r;
}

/* plain text, word-wrapped to the body width (a word longer than a line is cut at a character) */
static int wrap_w;
static void para(const char *col, const char *s) {
	char l[48];
	while (*s) {
		int n = 0, brk = 0;
		while (s[n] && n < (int)sizeof(l) - 1) {
			l[n] = s[n]; l[n + 1] = 0;
			if (text_w(l, FONT_SMALL) > wrap_w) break;
			if (s[n] == ' ') brk = n;
			n++;
		}
		if (s[n] && brk) n = brk;        /* break at the last space */
		if (!n) n = 1;
		memcpy(l, s, n); l[n] = 0;
		row(R_TEXT, col, l);
		s += n;
		while (*s == ' ') s++;
	}
}

static void drive_rows(const DRV *d, int running) {
	char s[48];
	row(R_HEAD, NULL, drive_name(d->drive));
	for (int i = 0; i < NTESTS; i++) {
		const RES *r = &d->res[i];
		if (!r->ran) continue;
		ROW *w = row(R_RES, NULL, tests[i].name);
		res_cols(i, r, w->b, s);
		if (s[0]) { w = row(R_OPS, C_GREY, ""); sprintf(w->b, "%s", s); }
	}
	if (running) return;
	if (d->ntests && d->fbytes < FILE_SIZE) {
		sprintf(s, "Test file %u KB only (low free space)", (unsigned)(d->fbytes >> 10));
		para(C_GREY, s);
	}
	if (d->reads_ran) { verify_text(s, d); para(d->bad_blocks ? C_ERR : C_OK, s); }
	if (d->err[0]) para(d->err[0] == 'E' ? C_ERR : NULL, d->err);
	if (d->ntests) {
		strcpy(s, "Total time ");
		time_text(s + strlen(s), d->total_ms);
		para(NULL, s);
		if (any_cut(d)) para(C_GREY, "* partial: 10 s limit or Stop");
		if (d->log[0]) { strcpy(s, "Log: "); strcat(s, d->log); para(C_GREY, s); }
		else para(C_ERR, "Log not saved");
	}
}

static void build_rows(void) {
	static const char *const items[3] = { "4:\\  Memory card", "0:\\  Phone memory", "4:\\ and 0:\\" };
	nrows = 0;
	if (state == S_MENU) {
		row(R_HEAD, NULL, "Drive");
		for (int i = 0; i < 3; i++) row(i == sel ? R_SEL : R_ITEM, NULL, items[i]);
		para(C_GREY, "Writes a 4 MB test file in its own folder X:\\sdbench.tmp, deletes it afterwards.");
		if (menu_msg[0]) para(C_ERR, menu_msg);
		return;
	}
	for (int i = 0; i < ndrv; i++) {
		if (state == S_RUN && i > di) break;
		if (i) row(R_TEXT, NULL, "");
		drive_rows(&drv[i], state == S_RUN && i == di);
	}
}

static void text(const char *s, int x1, int y1, int x2, int y2, int font, int align, const char *col) {
	wsprintf(ws, "%t", s);
	DrawString(ws, x1, y1, x2, y2, font, align | TEXT_NOFORMAT, col, C_NONE);
}

static void gui_onredraw(GUI *data) {
	(void)data;
	const int W = ScreenW(), H = ScreenH();
	const int fs = FONT_SMALL, fb = FONT_SMALL_BOLD, fm = FONT_MEDIUM_BOLD;
	const int hs = GetFontYSIZE(fs), hm = GetFontYSIZE(fm);
	const int lh = hs + 3;                       /* one body row */
	const int top = YDISP, body = top + hm + 8;  /* header: [top, body) */
	const int bottom = H - (hm + 6);             /* soft keys: [bottom, H) */
	char s[48], tint[4];
	const int xr = W - 12;                       /* rows end here; the scroll bar is right of it */

	wrap_w = xr - 4;
	build_rows();
	/* the running screen: current test + bar above the soft keys */
	const int prog_h = state == S_RUN ? lh + hs / 2 + 10 : 0;
	const int list_top = body + 3, list_bottom = bottom - prog_h - 2;
	const int vis = (list_bottom - list_top) / lh;
	const int max_scroll = nrows > vis ? nrows - vis : 0;
	if (state == S_RUN) scroll = max_scroll;    /* follow the newest result */
	if (scroll > max_scroll) scroll = max_scroll;
	if (scroll < 0) scroll = 0;

	DrawRectangle(0, top, W - 1, H - 1, 0, pal(COL_BG), pal(COL_BG));
	/* header: name left, screen right */
	DrawRectangle(0, top, W - 1, body - 1, 0, pal(COL_HDR_BG), pal(COL_HDR_BG));
	memcpy(tint, pal(COL_FG), 3);
	tint[3] = 30;                                /* the text colour, faint: lines and the selection */
	DrawLine(0, body - 1, W - 1, body - 1, 0, tint);
	text(APP_NAME, 6, top + 4, W - 7, body - 1, fm, TEXT_ALIGNLEFT, pal(COL_HDR_FG));
	text(state == S_MENU ? SDB_BUILD_TAG : state == S_RUN ? "Running" : "Results", W / 2, top + 4 + hm - hs - 1,
		W - 7, body - 1, fs, TEXT_ALIGNRIGHT, pal(COL_HDR_FG));

	/* rows */
	int y = list_top;
	for (int i = scroll; i < nrows && i < scroll + vis; i++, y += lh) {
		const ROW *r = &rows[i];
		const char *col = r->col ? r->col : pal(COL_FG);
		switch (r->kind) {
		case R_HEAD:
			text(r->a, 4, y + 1, xr, y + lh - 1, fb, TEXT_ALIGNLEFT, col);
			DrawLine(4, y + lh - 1, xr, y + lh - 1, 0, tint);
			break;
		case R_SEL:
			DrawRectangle(2, y + 1, xr + 2, y + lh - 1, 0, pal(COL_FG), tint);
			text(r->a, 12, y + 2, xr, y + lh - 1, fb, TEXT_ALIGNLEFT, col);
			break;
		case R_ITEM:
			text(r->a, 12, y + 2, xr, y + lh - 1, fs, TEXT_ALIGNLEFT, col);
			break;
		case R_RES:
			text(r->a, 4, y + 2, W / 2, y + lh - 1, fs, TEXT_ALIGNLEFT, col);
			text(r->b, W / 2 - 20, y + 2, xr, y + lh - 1, fs, TEXT_ALIGNRIGHT, col);
			break;
		case R_OPS:
			text(r->b, 4, y + 2, xr, y + lh - 1, fs, TEXT_ALIGNRIGHT, col);
			break;
		default:
			text(r->a, 4, y + 2, xr, y + lh - 1, fs, TEXT_ALIGNLEFT, col);
		}
	}
	/* scroll bar */
	if (max_scroll) {
		int x1 = W - 7, y1 = list_top, y2 = list_bottom - 1, len = y2 - y1;
		int th = len * vis / nrows;
		if (th < 10) th = 10;
		int ty = y1 + (len - th) * scroll / max_scroll;
		DrawRectangle(x1, y1, W - 3, y2, 0, pal(COL_SB), pal(COL_SB));
		DrawRectangle(x1, ty, W - 3, ty + th, 0, pal(COL_SB_SLD), pal(COL_SB_SLD));
	}
	/* progress: current test + bar */
	if (state == S_RUN) {
		DRV *d = &drv[di];
		int pct = 0;
		y = bottom - prog_h;
		DrawLine(0, y, W - 1, y, 0, tint);
		y += 3;
		s[0] = 0;
		if (stop_req) strcpy(s, "Stopping...");
		else if (cur < NTESTS) {
			const RES *r = &d->res[cur];
			const TEST *t = &tests[cur];
			uint32_t a = t->kind <= K_RSEQ ? r->bytes : r->ops;
			pct = (int)((uint64_t)a * 100 / Total(cur));
			int pt = (int)(ms(r->ticks) * 100 / CAP_MS);
			if (pt > pct) pct = pt;
			if (pct > 100) pct = 100;
			sprintf(s, "%s  %d/%d", t->name, cur + 1 + di * NTESTS, ndrv * NTESTS);
		}
		text(s, 4, y, W - 56, y + lh - 1, fs, TEXT_ALIGNLEFT, pal(COL_FG));
		if (!stop_req) {
			char p[8];
			sprintf(p, "%d%%", pct);
			text(p, W - 56, y, W - 5, y + lh - 1, fs, TEXT_ALIGNRIGHT, pal(COL_FG));
		}
		y += lh;
		int x2 = W - 5, bh = hs / 2;
		DrawRectangle(4, y, x2, y + bh, 0, pal(COL_PRG_BRD), pal(COL_PRG_BG));
		if (pct) DrawRectangle(5, y + 1, 5 + (x2 - 6 - 5) * pct / 100, y + bh - 1, 0, pal(COL_PRG_FG), pal(COL_PRG_FG));
	}
	/* soft keys (+ the scroll position on the results) */
	const char *l = "", *rr = "";
	if (state == S_MENU) l = "Start", rr = "Exit";
	else if (state == S_RUN) rr = stop_req ? "" : "Stop";
	else l = "Back", rr = "Exit";
	DrawRectangle(0, bottom, W - 1, H - 1, 0, pal(COL_HDR_BG), pal(COL_HDR_BG));
	DrawLine(0, bottom, W - 1, bottom, 0, tint);
	text(l, 6, bottom + 3, W / 2, H - 1, fm, TEXT_ALIGNLEFT, pal(COL_HDR_FG));
	text(rr, W / 2, bottom + 3, W - 7, H - 1, fm, TEXT_ALIGNRIGHT, pal(COL_HDR_FG));
	if (max_scroll && state == S_DONE) {
		sprintf(s, "%d/%d", scroll + 1, max_scroll + 1);
		text(s, W / 3, bottom + 3 + hm - hs - 1, W * 2 / 3, H - 1, fs, TEXT_ALIGNMIDDLE, pal(COL_HDR_FG));
	}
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

/* stops a run at once (in the key handler): partial result kept, files removed */
static void StopNow(void) {
	if (state != S_RUN) return;
	StopTimers();
	stop_req = 1;
	Step(NULL);
}

static int gui_onkey(GUI *data, GUI_MSG *msg) {
	int m = msg->gbsmsg->msg, k = msg->gbsmsg->submess;
	if (m != KEY_DOWN && m != LONG_PRESS) return 0;
	if (k == RED_BUTTON) {
		if (m != KEY_DOWN) return 0;
		StopNow();
		return 1;                      /* close */
	}
	switch (state) {
	case S_MENU:
		if (k == UP_BUTTON) sel = (sel + 2) % 3;
		else if (k == DOWN_BUTTON) sel = (sel + 1) % 3;
		else if (m == KEY_DOWN && (k == LEFT_SOFT || k == ENTER_BUTTON)) {
			menu_msg[0] = 0;
			if (!buf || !rbuf) strcpy(menu_msg, "No RAM for the 64 KB buffers");
			else if (sel == 0 && !drive_ok(4)) strcpy(menu_msg, "No memory card (4:\\)");
			else StartRun();
		} else if (m == KEY_DOWN && k == RIGHT_SOFT) return 1;
		break;
	case S_RUN:
		if (m == KEY_DOWN && k == RIGHT_SOFT) StopNow();
		break;
	case S_DONE:
		if (k == UP_BUTTON) scroll--;
		else if (k == DOWN_BUTTON) scroll++;
		else if (k == LEFT_BUTTON) scroll -= 6;
		else if (k == RIGHT_BUTTON) scroll += 6;
		else if (m == KEY_DOWN && k == LEFT_SOFT) { state = S_MENU; scroll = 0; }
		else if (m == KEY_DOWN && k == RIGHT_SOFT) return 1;
		if (scroll < 0) scroll = 0;   /* the upper bound: on redraw */
		break;
	}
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
}

static void maincsm_onclose(CSM_RAM *csm) {
	StopTimers();
	if (state == S_RUN) { stop_req = 1; Step(NULL); }   /* cleans up and logs */
	CloseFile();
	gui_id = 0;
	if (buf_raw) mfree(buf_raw);
	if (rbuf_raw) mfree(rbuf_raw);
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
#ifdef SDB_EMU
	tps = 217;
#else
	uint32_t div = (STM_CLC & MOD_CLC_RMC) >> MOD_CLC_RMC_SHIFT;
	tps = 26000000 / (div ? div : 1);
#endif
	buf_raw = malloc(BUF_SIZE + 32);
	if (buf_raw) buf = (uint8_t *)(((uint32_t)buf_raw + 31) & ~31u);
	rbuf_raw = malloc(BUF_SIZE + 32);
	if (rbuf_raw) rbuf = (uint8_t *)(((uint32_t)rbuf_raw + 31) & ~31u);
	rnd ^= GetSessionAge();
	if (!drive_ok(4)) sel = 1;   /* no card: phone memory */

	MAIN_CSM main_csm;
	LockSched();
	wsprintf((WSHDR *)&MAINCSM.maincsm_name, APP_NAME);
	CreateCSM(&MAINCSM.maincsm, &main_csm, 0);
	UnlockSched();
	return 0;
}
