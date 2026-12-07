/* bt-pan-fw flash part (Thumb, from FW_CODE_BASE; no .data/.bss): the idle hook that sets everything
 * up once per boot, the settings file, Connect/Disconnect with the BTPAN process and the session block
 * (both exist only while connecting/connected/disconnecting) and (the _RAM variant) the session
 * image's copy. The UI is ui.c, the LMAN/ENIP hooks pan_lman.c.
 *
 * One hook (tools/mkvkp.py writes it and checks the stock bytes):
 *   FW_IDLE_DESC  idle CSM_DESC word 0 (onMessage FW_IDLE_ONMSG) -> idle_msg: the first idle message
 *   after boot creates the resident block (fwapi.h); every idle CSM then gets the resident copy of its
 *   descriptor with the stock onMessage, so the hook runs again only for a new idle CSM. */
#include <swilib.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#include "fwapi.h"
#include "app.h"
#include "config.h"

#define GetProcGroup ((PGROUP * (*)(int)) LIB_ENTRY(0x463)) /* GBS_GetProcGroup */
#define FW_LGP_EXISTS_F ((int (*)(int))FW_LGP_EXISTS)
#define FW_LGP_ADD_WS_F ((void (*)(int, WSHDR *))FW_LGP_ADD_WS)
#define FW_IDLE_ONMSG_F ((int (*)(void *, void *))FW_IDLE_ONMSG)
#define IDLE_DESC ((const uint32_t *)FW_IDLE_DESC)
#define IDLE_DESC_WORDS 10 /* onMessage .. states (NEWSGOLD CSM_DESC) */

void ram_sync(void *from, void *to); /* sync.S */

/* the user switched Bluetooth on (local device flag 0x01). Not (0, 2): that = some BtAccessor holds a
 * Use, ours too; while one is held the firmware postpones the user's Off and switches the radio off
 * when the last accessor is deleted (ghidra-el71/bt-off-refused.txt), so the keeper tears down then */
static bool bt_on(void) {
#if defined(PAN_EMU_TEST) || defined(HOSTNET)
	return true; /* pmb887x has no BT chip (emu-bton.vkp only opens Bluetooth sett.); HOSTNET: no BT at all */
#else
	return GetPeripheryState(0, 1) == 1;
#endif
}

/* the session image, written by tools/mkvkp.py (FF in the build): XIP: {IMG_HDR address, 0, 0, 0};
 * RAM variant: {blob address, size, ABS32 word index table (u16), count} */
__attribute__((section(".rodata.img_desc"), used)) const volatile uint32_t img_desc[4] = {
	0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu};

/* for tools/mkvkp.py (the VKP's RAM line) */
__attribute__((section(".rodata.bt_pan_sizes"), used)) const uint32_t bt_pan_sizes[2] = {sizeof(struct res),
																						  sizeof(struct sess)};

#ifdef PAN_LOG
/* debug build: one line per call, "hh:mm:ss  sec.ms cepid text"; open/append/close each time (a crash
 * loses nothing). Card first, then the phone's disk. */
#ifdef HOSTNET
void pan_log(const char *s) { /* el71-native: to the runner's log (hostnet.c, hn_ctl op 1) */
	((int (*)(unsigned, unsigned))(0x0F000000u + 8u * 402u))(1u, (unsigned)s);
}
#else
void pan_log(const char *s) {
	static const char *const path[2] = {"4:\\btpan.log", "0:\\btpan.log"};
	char b[200];
	TDate d;
	TTime t;
	uint32_t err, tk = GetSessionAge(), ms = tk / 200u * 923u + tk % 200u * 923u / 200u; /* 4.615 ms ticks */
	int n, f = -1, i;
	struct res *hr = pan_hb_res(); /* BTPAN: the file system may block too (hang detector) */
	uint8_t hs = hr ? hr->hb_stage : 0;

	GetDateTime(&d, &t);
	n = snprintf(b, sizeof(b), "%02u:%02u:%02u %5u.%03u %04X %s\r\n", t.hour, t.min, t.sec, (unsigned)(ms / 1000u),
				 (unsigned)(ms % 1000u), (unsigned)GBS_GetCurCepid(), s);
	if (n < 0)
		return;
	if (n >= (int)sizeof(b))
		n = sizeof(b) - 1;
	if (hr)
		pan_hb(HB_LOG);
	for (i = 0; i < 2 && f < 0; ++i)
		f = sys_open(path[i], A_WriteOnly + A_Create + A_Append + A_BIN, P_READ + P_WRITE, &err);
	if (f >= 0) {
		sys_write(f, b, n, &err);
		sys_close(f, &err);
	}
	if (hr)
		pan_hb(hs);
}
#endif /* HOSTNET */
#endif /* PAN_LOG */

/* ------------------------------------------------------------------ settings file */

static void config_apply(struct res *r) {
	unsigned i, any = 0;

	r->cfg.name[sizeof(r->cfg.name) - 1] = 0;
	r->cfg.flags &= PAN_CFG_AUTO | PAN_CFG_NORECON;
	for (i = 0; i < 6; ++i)
		any |= r->cfg.mac[i];
	r->addr_ok = any != 0;
#ifdef HOSTNET
	/* el71-native: the link is the runner's host network (hostlink.c); no peer to choose, always connect at boot
	 * and reconnect */
	r->addr_ok = 1;
	r->cfg.flags = PAN_CFG_AUTO;
#endif
}

static void config_load(struct res *r) {
#ifdef HOSTNET
	memset(&r->cfg, 0, sizeof(r->cfg)); /* el71-native: no settings file (0:\\System\\btpan.cfg is not read) */
	r->cfg.magic = PAN_CFG_MAGIC;
	config_apply(r);
	return;
#endif
	uint32_t err;
	PAN_CFG c;
	int f = sys_open(PAN_CFG_PATH, A_ReadOnly + A_BIN, P_READ, &err);

	memset(&r->cfg, 0, sizeof(r->cfg));
	r->cfg.magic = PAN_CFG_MAGIC;
	if (f >= 0) {
		if (sys_read(f, &c, sizeof(c), &err) == (int)sizeof(c) && c.magic == PAN_CFG_MAGIC)
			memcpy(&r->cfg, &c, sizeof(c));
		sys_close(f, &err);
	}
	config_apply(r);
}

static void config_save(struct res *r) {
	uint32_t err;
	int f;

	if (!isdir(PAN_CFG_DIR, &err))
		sys_mkdir(PAN_CFG_DIR, &err);
	f = sys_open(PAN_CFG_PATH, A_WriteOnly + A_Create + A_Truncate + A_BIN, P_READ + P_WRITE, &err);
	if (f < 0)
		return;
	sys_write(f, &r->cfg, sizeof(r->cfg), &err);
	sys_close(f, &err);
}

/* MMI only */
void app_set_peer(struct res *r, const uint8_t mac[6], const char *name) {
	memcpy(r->cfg.mac, mac, 6);
	strncpy(r->cfg.name, name, sizeof(r->cfg.name) - 1);
	r->cfg.name[sizeof(r->cfg.name) - 1] = 0;
	config_apply(r);
	config_save(r);
	PLOG("peer %02X:%02X:%02X:%02X:%02X:%02X \"%s\"", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], r->cfg.name);
}

static void keep_start(struct res *r);

/* MMI only. Reconnect switched off: stop retrying (a session that is up stays) */
void app_set_flags(struct res *r, unsigned flags) {
	r->cfg.flags = flags;
	config_apply(r);
	config_save(r);
	if ((flags & PAN_CFG_NORECON) && r->want == WANT_KEEP)
		r->want = r->s ? WANT_ONCE : WANT_NONE;
	PLOG("flags %u want %u", r->cfg.flags, r->want);
}

/* ------------------------------------------------------------------ the session image */

#ifdef IMG_RAM
/* copy to the heap, relocate the ABS32 words that point into the image (linked at 0) */
static const IMG_HDR *img_load(struct res *r) {
	uint32_t size = img_desc[1], n = img_desc[3], i;
	const uint8_t *blob = (const uint8_t *)img_desc[0];
	const uint16_t *rel = (const uint16_t *)img_desc[2];
	uint8_t *raw = malloc(size + 32), *p;

	if (!raw)
		return NULL;
	p = (uint8_t *)(((uint32_t)raw + 31) & ~31u);
	memcpy(p, blob, size);
	for (i = 0; i < n; ++i)
		((uint32_t *)p)[rel[i]] += (uint32_t)p;
	ram_sync(p, p + size);
	r->img_raw = raw;
	return (const IMG_HDR *)p;
}
#define IMG_RAM_FREE(r) (mfree((r)->img_raw), (r)->img_raw = NULL)
#else
static const IMG_HDR *img_load(struct res *r) {
	(void)r;
	return (const IMG_HDR *)img_desc[0];
}
#define IMG_RAM_FREE(r) ((void)0)
#endif

/* BTPAN, on MSG_FREE: the teardown is complete (finish_stop: L2CAP closed, accessor deleted, SDev
 * apps restored, ENIP driver unregistered, LMAN hooks, contexts and PDP DNS restored by pan_lman_down).
 * Stop whatever session timer might still be armed, release the socket registration, free, and kill
 * the process (from its own handler: the firmware marks it and removes it when the handler returns,
 * FUN_a009600e state 2; the bt-pan elf does the same). */
static void session_free(struct res *r) {
	struct sess *s = r->s;
	GBSTMR *t[] = {&s->conn_timer, &s->watch_timer, &s->finalize_timer, &s->panu.setup_timer,
				   &s->panu.rx_timer, &s->panu.close_timer, &s->panu.acl_timer, &s->netif.dhcp_timer,
				   &s->netif.tx_retry_timer};
	unsigned i;

	for (i = 0; i < sizeof(t) / sizeof(t[0]); ++i)
		if (IsTimerProc(t[i]))
			GBS_StopTimer(t[i]);
	LockSched();
	r->s = NULL;
	r->img = NULL;
	r->error_at = GetSessionAge();
	UnlockSched();
	mfree(s);
	IMG_RAM_FREE(r);
	if (pan_lman_detach()) { /* else something may still send to us: keep the process (idle) */
		KillGBSproc(PAN_CEPID);
#ifdef PAN_EMU_TEST
		r->emu_killed++;
#endif
	}
}

/* ------------------------------------------------------------------ the BTPAN process */

/* ElfPack's SUBPROC replacement (fwglue.h): run f(a, b) in our process */
void app_subproc(void *f, void *a, void *b) {
	GBS_SendMessage(PAN_CEPID, MSG_CALL, (int)f, a, b);
}

/* pan_lman_poll (BTPAN, 1 s): the receive poll must keep running (the process exists: res() works) */
void bt_pan_rx_guard(void) {
	struct res *r = res();

	if (r->s && r->img)
		r->img->rx_guard();
}

static void process_messages(void) {
	struct res *r = res();
	GBS_MSG msg;

	if (!GBS_RecActDstMessage(&msg))
		return;
#ifdef PAN_LOG
	r->hb_msg = (uint16_t)GBS_MSG_ID(msg.msg);
	r->hb_stage = HB_MSG;
	r->hb++;
#endif
	switch (GBS_MSG_ID(msg.msg)) {
		case MSG_CALL:
			PAN_HB(HB_CALL);
			((void (*)(void *, void *))msg.submess)(msg.data0, msg.data1);
			break;
		case MSG_FREE:
			PLOG("session freed (rx %u tx %u B)", r->s ? (unsigned)r->s->rx_bytes : 0, r->s ? (unsigned)r->s->tx_bytes : 0);
			if (r->s)
				session_free(r);
			break;
		default:
			if (r->s && r->img)
				r->img->message(&msg);
			else if (GBS_MSG_ID(msg.msg) == MSG_BTA) {
				PLOG("late BT event after the session");
				GBS_DestroyMessage(&msg);
			} /* a late accessor event: long messages are the receiver's */
			break;
	}
#ifdef PAN_LOG
	r->hb_stage = HB_IDLE; /* r: the resident block stays (the process may be gone after MSG_FREE) */
	r->hb++;
#endif
}

/* MMI, on Connect (the group is created once and stays: the firmware cannot delete groups) */
static int create_process(struct res *r) {
	/* group priority 0x60 (was 0x80, the lowest of all: starved behind the ElfLoader helper 110 while a radio
	 * decoded = the 2026-11-18 hang; S65 elf: same, D85). Takes effect after a reboot (groups persist). */
	static const PGROUP group = {PAN_GROUP, "T_NETFW", 0x60, 0x4000, 1}; /* el71-native: no BT naming */

	if (GetGBSProcAddress(PAN_CEPID))
		return 0;
	r->group = group;
	if (!GetProcGroup(PAN_CEPID))
		CreateICL(&r->group);
	CreateGBSproc(PAN_CEPID, "NETFW", (void (*)(void))r->tramp, 0x80, 0);
	return GetGBSProcAddress(PAN_CEPID) && res() == r;
}

/* ------------------------------------------------------------------ MMI */

int app_connect(struct res *r) {
	const IMG_HDR *img;
	struct sess *s;

	if (r->s)
		return 0;
	if (!r->addr_ok || r->patch == PATCH_OLD)
		return -1;
	r->error_at = GetSessionAge();
	if ((!HOSTNET_ON && link_busy()) || GetGBSProcAddress(PAN_CEPID)) { /* nothing destructive: just say who has it */
		r->error = link_busy() && GetGBSProcAddress(ELF_CEPID) ? 4 : 3;
		PLOG("connect: busy (link_busy %d, proc %d, elf %d)", link_busy(), GetGBSProcAddress(PAN_CEPID) != 0,
			 GetGBSProcAddress(ELF_CEPID) != 0);
		return -1;
	}
	r->error = 2; /* "no memory" unless both blocks are there */
#ifdef PAN_EMU_TEST
	r->emu_conn = -(int)((const volatile uint32_t *)FW_HEAP_STATS)[0x30 / 4];
#endif
	if (!(s = malloc(sizeof(*s)))) {
		PLOG("connect: no memory for the session (%u B)", (unsigned)sizeof(*s));
		return -1;
	}
	if (!(img = img_load(r)) || img->magic != IMG_MAGIC || img->version != IMG_VERSION) {
		IMG_RAM_FREE(r);
		mfree(s);
		PLOG("connect: image load failed");
		return -1;
	}
	memset(s, 0, sizeof(*s));
	LockSched();
	r->img = img;
	r->s = s;
	UnlockSched();
	if (!create_process(r)) {
		LockSched();
		r->s = NULL;
		r->img = NULL;
		UnlockSched();
		IMG_RAM_FREE(r);
		mfree(s);
		r->error = 3;
		PLOG("connect: process 0x%X not created", PAN_CEPID);
		return -1;
	}
	r->error = 0;
	PLOG("connect: session %X, process up, peer %02X:%02X:%02X:%02X:%02X:%02X", (unsigned)s, r->cfg.mac[0],
		 r->cfg.mac[1], r->cfg.mac[2], r->cfg.mac[3], r->cfg.mac[4], r->cfg.mac[5]);
	pan_lman_attach(); /* queued first: done before the session's MSG_INIT */
	img->start();
#ifdef PAN_EMU_TEST
	r->emu_made++;
	r->emu_conn += (int)((const volatile uint32_t *)FW_HEAP_STATS)[0x30 / 4];
#endif
	return 0;
}

/* teardown runs in the BTPAN process */
void app_disconnect(struct res *r) {
	PLOG("disconnect (session %d)", r->s != NULL);
	if (r->s)
		GBS_SendMessage(PAN_CEPID, MSG_STOP, 0, 0, 0);
}

/* MMI: a consistent copy (BTPAN may free the session in between otherwise) */
void app_status(struct res *r, APP_STATUS *st) {
	struct sess *s;

	memset(st, 0, sizeof(*st));
	LockSched();
	if ((s = r->s)) {
		st->running = true;
		st->state = s->panu.state;
		st->online = s->netif.registered;
		st->link_up = s->link_up;
		st->rx = s->rx_bytes;
		st->tx = s->tx_bytes;
	}
	UnlockSched();
	if (!st->running && r->want) {
		int32_t d = (int32_t)(r->retry_at - GetSessionAge());

		st->bt_off = !bt_on();
		st->retry_in = d > 0 ? ((uint32_t)d * 3u + 649u) / 650u : 1; /* 4.615 ms ticks -> s, rounded up */
	}
}

/* ------------------------------------------------------------------ keeper: power-on and reconnect */

/* MMI, every KEEP_TICK while the link is wanted or a session exists. A session that ends:
 *   WANT_ONCE (Connect in the menu): it had an address and "reconnect" is on -> WANT_KEEP, else done;
 *   WANT_KEEP (reconnecting or connect at power-on): try again after RETRY_TICKS, whatever the reason.
 * Refusals that waiting does not cure (no device, no memory, Bluetooth or the link busy) end it.
 * While Bluetooth is off nothing is tried (the attempt waits; a Use taken then would power it back on);
 * a session when the user switches it off is torn down like Disconnect, "want" stays (reconnect). */
#define KEEP_TICK 216u     /* 1 s */
#define RETRY_TICKS 2167u  /* 10 s (user, was 15 s) */
#define BOOT_TICKS 2167u   /* 10 s after the first idle screen */
#define RES_OF_KEEP(t) ((struct res *)((char *)(t) - offsetof(struct res, keep_timer)))

#ifdef PAN_LOG
/* ------------------------------------------------------------------ hang detector (debug build) */

/* MMI, every keeper tick while a session exists: BTPAN's heartbeat (r->hb, PAN_HB) has not moved for
 * HANG_TICKS -> log where it was (stage, message), the session counters, our process's queue and its
 * group's Nucleus task (EL71v45: group block = word FW_GBS_GROUPS + 8 + 0x1B * 4, magic "pgrp" at +04,
 * the TCB at +38 (FUN_a0095856), mailbox +EC, state u8 +121, current process +12C; TCB (Nucleus PLUS,
 * NU_Task_Information/TCC_Suspend_Task): +0C "TASK", +10 name, +18 u8 status, +19 delayed suspend,
 * +1A priority, +1C scheduled count, +24/+28 stack start/end, +2C saved SP, +38 protect held,
 * +68 cleanup, +6C suspend block (its +0C = the semaphore/mailbox/queue/event group it waits on));
 * then the 32 words at the saved SP (return addresses = the call chain). Then every 5 s for a minute
 * a short line (a growing scheduled count / moving SP = it runs, i.e. spins). Read-only, no locks
 * but LockSched for the session copy. */
#define HANG_TICKS 1517u /* 7 s */
#define HANG_EVERY 1083u /* 5 s */
#define HANG_LINES 13u
#define RAM_WORD_OK(a) ((a) >= 0xA8000000u && (a) < 0xAE000000u && !((a) & 3u))
#define RD32(a) (*(const volatile uint32_t *)(a))
#define RD16(a) (*(const volatile uint16_t *)(a))
#define RD8(a) (*(const volatile uint8_t *)(a))
#define GRP_MAGIC 0x70726770u  /* "pgrp" */
#define TASK_MAGIC 0x5441534Bu /* "TASK" */

static const char hb_names[HB_N][6] = {"idle", "msg", "call", "erun", "erel", "btwr", "btdlv", "drain",
	"rxpkt", "ealoc", "eport", "gbsnd", "Twtch", "Tconn", "Tfin", "Ttxrt", "Trxpl", "Tlman", "log", "bta",
	"stop", "Tpanu", "lman"};
static const char nu_status[13][6] = {"ready", "pure", "sleep", "mbox", "queue", "pipe", "sema", "event",
	"part", "mem", "drv", "fin", "term"};

static uint32_t hang_task(void) {
	uint32_t g = RD32(FW_GBS_GROUPS + 8u + PAN_GROUP * 4u);

	if (!RAM_WORD_OK(g) || RD32(g + 4) != GRP_MAGIC || RD32(g + 0x38 + 0x0C) != TASK_MAGIC)
		return 0;
	return g + 0x38;
}

static void hang_stack(uint32_t t) {
	uint32_t sp = RD32(t + 0x2C), end = RD32(t + 0x28);
	unsigned i, k, n;
	char b[120];

	if (!RAM_WORD_OK(sp) || sp < RD32(t + 0x24) || sp >= end)
		return;
	n = (end - sp) / 4u;
	if (n > 32)
		n = 32;
	for (i = 0; i < n; i += 8) {
		int o = snprintf(b, sizeof(b), "HANG sp+%02X:", i * 4u);

		for (k = i; k < i + 8 && k < n && o > 0 && o < (int)sizeof(b); ++k)
			o += snprintf(b + o, sizeof(b) - o, " %08X", (unsigned)RD32(sp + k * 4u));
		pan_log(b);
	}
}

/* every Nucleus task that is ready (could run) or holds a protect: name/priority/status/scheduled count
 * (the created-task ring, TCB +00/+04; a ready task whose count grows between two lines takes the CPU) */
static void hang_tasks(uint32_t t0) {
	uint32_t t = t0;
	unsigned n = 0, i;
	char b[140], nm[9];
	int o = snprintf(b, sizeof(b), "HANG ready:");

	do {
		unsigned st = RD8(t + 0x18);

		if (st == 0 || RD32(t + 0x38)) {
			for (i = 0; i < 8; ++i) {
				unsigned c = RD8(t + 0x10 + i);

				nm[i] = c >= 32 && c < 127 ? (char)c : (c ? '.' : 0);
			}
			nm[8] = 0;
			if (o > 100) {
				pan_log(b);
				o = snprintf(b, sizeof(b), "HANG ready:");
			}
			o += snprintf(b + o, sizeof(b) - o, " %s/%u/%u/%u%s", nm, RD8(t + 0x1A), st, (unsigned)RD32(t + 0x1C),
						  RD32(t + 0x38) ? "/P" : "");
		}
		t = RD32(t + 4);
	} while (++n < 120 && t != t0 && RAM_WORD_OK(t) && RD32(t + 0x0C) == TASK_MAGIC);
	pan_log(b);
}

static const char *hb_name(unsigned st) {
	st &= ~HB_AFTER;
	return st < HB_N ? hb_names[st] : "?";
}

static void hang_check(struct res *r) {
	uint32_t now = GetSessionAge(), hb = r->hb, t = hang_task(), g = t ? t - 0x38 : 0, sp = 0, sch = 0;
	char *p = GetGBSProcAddress(PAN_CEPID);
	unsigned secs, st = 0xFF, q = p ? RD16(p + 0x1C) : 0xFFFF, busy = p ? RD8(p + 0x58) : 0xFF;
	unsigned stage = r->hb_stage;

	if (hb != r->hb_seen) {
		if (r->hb_reports)
			PLOG("HANG over: BTPAN moved again after %u s", (unsigned)((now - r->hb_at) * 3u / 650u));
		r->hb_seen = hb;
		r->hb_at = now;
		r->hb_reports = r->hb_dumps = 0;
		return;
	}
	if (now - r->hb_at < HANG_TICKS + r->hb_reports * HANG_EVERY || r->hb_reports >= HANG_LINES)
		return;
	secs = (now - r->hb_at) * 3u / 650u;
	if (t) {
		st = RD8(t + 0x18);
		sp = RD32(t + 0x2C);
		sch = RD32(t + 0x1C);
	}
	if (r->hb_reports++) { /* follow-up */
		PLOG("HANG +%u s: %s %s msg %04X q %u busy %u | task st %u sch %u (+%u) sp %X", secs,
			 stage & HB_AFTER ? "after" : "in", hb_name(stage), r->hb_msg, q, busy, st, (unsigned)sch,
			 (unsigned)(sch - r->hb_sched), (unsigned)sp);
		if (t && sp != r->hb_sp && r->hb_dumps < 3) {
			r->hb_dumps++;
			hang_stack(t);
		}
		if (t && r->hb_reports <= 3)
			hang_tasks(t);
		r->hb_sp = sp;
		r->hb_sched = sch;
		return;
	}
	PLOG("HANG BTPAN no heartbeat %u s: %s %s msg %04X hb %u | proc %X q %u busy %u | grp %X st %u cur %X", secs,
		 stage & HB_AFTER ? "after" : "in", hb_name(stage), r->hb_msg, (unsigned)hb, (unsigned)p, q, busy,
		 (unsigned)g, g ? RD8(g + 0x121) : 0xFFu, g ? (unsigned)RD32(g + 0x12C) : 0u);
	{
		struct sess *s;
		unsigned v[13] = {0};
		int ok = 0;

		LockSched();
		if ((s = r->s)) {
			struct bt_panu *u = &s->panu;
			ENIP_MODULE *m = &s->netif.module;

			v[0] = u->rx_calls;
			v[1] = u->rx_drained;
			v[2] = u->rx_head - u->rx_tail;
			v[3] = (unsigned)u->rx_held;
			v[4] = u->bt_pool ? u->bt_pool[0] : 0;
			v[5] = u->bt_pool ? u->bt_pool[1] : 0;
			v[6] = u->dbg_tx_ok;
			v[7] = u->dbg_tx_fail;
			v[8] = (unsigned)s->netif.tx_posted;
			v[9] = m->is_run_posted;
			v[10] = m->is_running;
			v[11] = m->port.packets_queue.first != 0;
			v[12] = s->netif.tx_retry_len;
			ok = 1;
		}
		UnlockSched();
		if (ok)
			PLOG("HANG sess rx cb %u dr %u ring %u held %u pool %u | tx ok %u fail %u pool %u | ip posted %u/%u run %u "
				 "q %u retry %u", v[0], v[1], v[2], v[3], v[4], v[6], v[7], v[5], v[8], v[9], v[10], v[11], v[12]);
	}
	if (!t) {
		PLOG("HANG no task (group %X)", (unsigned)RD32(FW_GBS_GROUPS + 8u + PAN_GROUP * 4u));
		return;
	}
	{
		uint32_t inf = RD32(t + 0x6C), obj = RAM_WORD_OK(inf) ? RD32(inf + 0x0C) : 0;
		char nm[9];
		unsigned i;

		for (i = 0; i < 8; ++i) {
			unsigned c = RAM_WORD_OK(obj) ? RD8(obj + 0x10 + i) : 0;

			nm[i] = c >= 32 && c < 127 ? (char)c : (c ? '.' : 0);
		}
		nm[8] = 0;
		PLOG("HANG task %X st %u %s ds %u pri %u sch %u sp %X stk %X-%X prot %X", (unsigned)t, st,
			 st < 13 ? nu_status[st] : "?", RD8(t + 0x19), RD8(t + 0x1A), (unsigned)sch, (unsigned)sp,
			 (unsigned)RD32(t + 0x24), (unsigned)RD32(t + 0x28), (unsigned)RD32(t + 0x38));
		PLOG("HANG wait cln %X inf %X obj %X \"%s\"%s", (unsigned)RD32(t + 0x68), (unsigned)inf, (unsigned)obj, nm,
			 obj && obj == g + 0xEC ? " (own group mailbox: idle)" : "");
	}
	r->hb_sp = sp;
	r->hb_sched = sch;
	r->hb_dumps = 1;
	hang_stack(t);
	hang_tasks(t);
}
#endif

static void keep_tick(GBSTMR *t) {
	struct res *r = RES_OF_KEEP(t);
	APP_STATUS st;

	app_status(r, &st);
	if (st.running) {
#ifdef PAN_LOG
		hang_check(r);
#endif
		r->was_running = true;
		if (st.online)
			r->had_link = true;
		if (!bt_on() && !r->bt_off_stop) { /* the user switched BT off: our accessor's Use holds it on */
			struct sess *s;
			bool stopping;

			LockSched();
			stopping = (s = r->s) && s->stopping;
			UnlockSched();
			r->bt_off_stop = true;
			if (r->want == WANT_ONCE && !(r->cfg.flags & PAN_CFG_NORECON))
				r->had_link = true; /* not the link's fault: back when BT is on again */
			PLOG("keeper: Bluetooth switched off -> disconnect (stopping %d, want %u)", stopping, r->want);
			if (!stopping)
				app_disconnect(r); /* = the user's Disconnect teardown; the firmware then switches off */
		}
	} else {
		if (r->was_running) { /* the session ended */
			r->was_running = false;
#ifdef PAN_EMU_TEST
			r->had_link = true; /* no BT chip: every session fails; test the reconnect loop with it */
#endif
			if (r->want == WANT_ONCE)
				r->want = r->had_link && !(r->cfg.flags & PAN_CFG_NORECON) ? WANT_KEEP : WANT_NONE;
			PLOG("keeper: session ended, had_link %d error %u -> want %u, was online %u s", r->had_link, r->error, r->want,
				 r->had_link && r->online_since ? (unsigned)((GetSessionAge() - r->online_since) * 60u / 13001u) : 0u);
			r->had_link = false;
			r->retry_at = GetSessionAge() + RETRY_TICKS;
			if (r->bt_off_stop) { /* the menu: "Bluetooth is off" (or "Waiting for Bluetooth" while wanted) */
				r->bt_off_stop = false;
				r->error = 5;
				r->error_at = GetSessionAge();
			}
		}
		if (!r->addr_ok)
			r->want = WANT_NONE;
		if (r->want && (int32_t)(GetSessionAge() - r->retry_at) >= 0 && bt_on()) {
			r->retry_at = GetSessionAge() + RETRY_TICKS;
			PLOG("keeper: attempt (want %u)", r->want);
			if (app_connect(r) < 0 && r->error != 1)
				r->want = WANT_NONE;
			else if (r->s)
				r->was_running = true;
		}
		if (!r->want && !r->s)
			return; /* nothing to keep */
	}
	GBS_StartTimerProc(&r->keep_timer, KEEP_TICK, keep_tick);
}

/* (re)start: IsTimerProc also says yes for a timer that fired and was not started again */
static void keep_start(struct res *r) {
	if (IsTimerProc(&r->keep_timer))
		GBS_StopTimer(&r->keep_timer);
	GBS_StartTimerProc(&r->keep_timer, KEEP_TICK, keep_tick);
}

void app_user_connect(struct res *r) {
	if (r->s)
		return;
	r->error_at = GetSessionAge();
	PLOG("user: connect (bt_on %d)", bt_on());
	if (!bt_on()) {
		r->error = 5;
		return;
	}
	if (app_connect(r) < 0)
		return;
	r->want = WANT_ONCE;
	r->had_link = false;
	r->was_running = true;
	keep_start(r);
}

void app_user_disconnect(struct res *r) {
	PLOG("user: disconnect (want %u)", r->want);
	r->want = WANT_NONE;
	r->error = 0;
	app_disconnect(r);
}

/* ------------------------------------------------------------------ boot */

/* ------------------------------------------------------------------ the resident block */

/* any process: the TXT_MARK text in the firmware's dynamic LGP table (60 x {id, type 1 = WS, WSHDR *}) */
struct res *res_find(void) {
	const volatile uint32_t *t = (const volatile uint32_t *)MX_FW_LGP_TABLE;
	const uint16_t *b;
	uint32_t v = 0;
	unsigned i, k;
	struct res *r;

	for (i = 0; i < 60 && !(t[i * 3] == TXT_MARK && t[i * 3 + 1] == 1); ++i)
		;
	if (i == 60 || !t[i * 3 + 2] || !(b = ((WSHDR *)t[i * 3 + 2])->wsbody) || b[0] != 8)
		return NULL;
	for (k = 1; k <= 8; ++k) {
		unsigned c = b[k];

		v = v << 4 | (c <= '9' ? c - '0' : c - 'A' + 10);
	}
	r = (struct res *)v;
	if (v < 0xA8000000u || v >= 0xB0000000u || (v & 3) || r->magic != RES_MAGIC)
		return NULL;
	return r;
}

/* MMI, at boot: the marker LGP text = the block's address (or "0": nothing, but loaded this boot) */
static void mark(struct res *r) {
	WSHDR w;
	uint16_t body[10];
	uint32_t v = (uint32_t)r;
	int k;

	CreateLocalWS(&w, body, 9);
	if (r) {
		body[0] = 8;
		for (k = 8; k >= 1; --k, v >>= 4)
			body[k] = "0123456789ABCDEF"[v & 15];
	} else {
		body[0] = 1;
		body[1] = '0';
	}
	FW_LGP_ADD_WS_F(TXT_MARK, &w);
}

static int init(struct res *r) {
	r->tramp[0] = 0xE51FF004u; /* ldr pc,[pc,#-4]: the BTPAN process handler */
	r->tramp[1] = (uint32_t)process_messages;
	r->magic = RES_MAGIC;
	config_load(r);
	r->patch = hooks_patch_state();
	mark(r); /* res_find() works from here */
	pan_lman_init(); /* the gateway and veneers (no firmware registration) */
	PLOG("boot: bt-pan-fw debug log, block %X, flags %u, peer %d \"%s\", patch %d", (unsigned)r, r->cfg.flags,
		 r->addr_ok, r->cfg.name, r->patch);
	ram_sync(r, r + 1);
	if ((r->cfg.flags & PAN_CFG_AUTO) && r->addr_ok && r->patch != PATCH_OLD) {
		r->want = r->cfg.flags & PAN_CFG_NORECON ? WANT_ONCE : WANT_KEEP;
		r->retry_at = GetSessionAge() + BOOT_TICKS;
		keep_start(r);
	}
#ifdef HOSTNET
	return 1; /* el71-native (user 2026-12-07): no menus, no Bluetooth UI; the keeper connects by itself */
#else
	return ui_init(r);
#endif
}

/* idle screen CSM onMessage: sets up once per boot (the marker text lives in RAM, a reboot clears it) */
int idle_msg(CSM_RAM *csm, void *msg) {
	struct res *r;
	int i;

	if (!FW_LGP_EXISTS_F(TXT_MARK)) {
		if ((r = malloc(sizeof(*r)))) {
			memset(r, 0, sizeof(*r));
			init(r); /* without menuext the block stays unused (the menu holds nothing) */
		} else {
			mark(NULL);
		}
	}
	r = res_find();
	if (r && csm->constr == (void *)IDLE_DESC) {
		for (i = 0; i < IDLE_DESC_WORDS; ++i)
			r->idle_desc[i] = IDLE_DESC[i];
		r->idle_desc[0] = FW_IDLE_ONMSG;
		csm->constr = (void *)r->idle_desc;
	}
	return FW_IDLE_ONMSG_F(csm, msg);
}
