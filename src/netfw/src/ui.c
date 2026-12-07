/* bt-pan-fw UI, added through the menuext patch (menuext.h, v2); everything runs in MMI:
 *
 *   Bluetooth sett.   last item "Интернет по BT" / "BT internet" (menuext static item): opens our menu,
 *                     built by the same firmware settings-menu builder (FUN_a06ff67a):
 *                       1 "Подключить"/"Отключить"; line 2: "<device>" or the state, online: bytes
 *                         in/out and the time, waiting: "Повтор через N с"
 *                       2 "Автоподключение" (at power-on)  line 2 Вкл/Выкл (default off)
 *                       3 "Переподключение" (link lost)    line 2 Вкл/Выкл (default on)
 *   Known devices -> Options   checkbox "Для интернета" after "Use as audio", drawn and selected
 *                     like the stock checkbox; only one device has it (the settings file holds one
 *                     address), checking another device moves it
 *
 * Texts: Russian when the phone's language is (lang_ru), else English; UTF-8 through the firmware's
 * utf8_2ws (wsprintf %s takes Latin-1). Menu texts are dynamic LGPs (the builder takes LGP ids). */
#include <swilib.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stddef.h>
#include <string.h>

#include "app.h"
#include "bt.h"
#include "pan_lman.h"
#include "menuext.h"

/* firmware (fw/<FW>.h) */
#define FW_LGP_ADD_WS_F ((void (*)(int, WSHDR *))FW_LGP_ADD_WS)
#define FW_LGP_EXISTS_F ((int (*)(int))FW_LGP_EXISTS)

#define UI_POLL 54u /* 0.25 s */
#define ERR_SHOW 6500u /* "no connection" stays 30 s (GetSessionAge: 4.615 ms) */

/* Our menu asks its texts only when it (re)creates the items (FUN_a06ff3dc via the MENU_DESC
 * A0876350 of the builder): RefreshGUI only redraws them. While the menu exists, the MMI timer compares
 * what it would show with what it shows and, when that changed and the menu is on top, makes it ask
 * again: Menu_SetItemCountDyn(gui, same count), as the firmware's own lists do. */
/* State: the resident block (fwapi.h). The UI never uses res() (that needs our process, which
 * exists only while connected): the callbacks get it from their MX_ITEM (.user) or the menu's user
 * pointer (+0 = the builder's 3rd argument), the timer from its GBSTMR. */
#define api (r->api)
#define online_since (r->online_since)
#define shown (r->shown)
#define RES_OF_TIMER(t) ((struct res *)((char *)(t) - offsetof(struct res, ui_timer)))
#define FW_ML_BUILD_F ((void (*)(const void *, const void *, void *, void (*)(void *), int, int, int, const void *))FW_ML_BUILD)
#define NO_LGP 0x7FFFFFFF

/* the phone's language: Russian when the stock "Search" (LGP 0DAE, Bluetooth sett.) is Cyrillic */
static bool lang_ru(void) {
	WSHDR w;
	uint16_t body[8];

	CreateLocalWS(&w, body, 7);
	GetLangMesIntoWS(0x0DAE, &w);
	return body[0] && body[1] >= 0x400 && body[1] < 0x500;
}
#define L(ru, en) (lang_ru() ? (ru) : (en))

static void ws_text(void *ws, const char *s) {
	utf8_2ws(ws, s, strlen(s));
}

/* the firmware registers a copy of the text (FUN_a09671ec: AllocWS + wstrncpy) */
static bool add_text(int id, const char *s) {
	WSHDR w;
	uint16_t body[100];

	if (FW_LGP_EXISTS_F(id))
		return true;
	CreateLocalWS(&w, body, 98);
	ws_text(&w, s);
	FW_LGP_ADD_WS_F(id, &w);
	return true;
}


/* rewrite the firmware's copy of a dynamic LGP text (registered with room for the longest) */
static void set_text(int id, const char *s) {
	const volatile uint32_t *t = (const volatile uint32_t *)MX_FW_LGP_TABLE;
	WSHDR w, *d;
	uint16_t body[40];
	unsigned i, n;

	for (i = 0; i < 60 && !(t[i * 3] == (uint32_t)id && t[i * 3 + 1] == 1); ++i)
		;
	if (i == 60 || !(d = (WSHDR *)t[i * 3 + 2]))
		return;
	CreateLocalWS(&w, body, 38);
	ws_text(&w, s);
	n = body[0] < d->maxlen ? body[0] : d->maxlen;
	for (i = 1; i <= n; ++i)
		d->wsbody[i] = body[i];
	d->wsbody[0] = n;
}

/* ------------------------------------------------------------------ our menu */

static const char *status_text(struct res *r, const APP_STATUS *st) {

	if (!st->running && r->patch == PATCH_OLD) return L("Старый патч браузера", "Old browser patch");
	if (!st->running && st->retry_in)
		return st->bt_off ? L("Ждёт Bluetooth", "Waiting for Bluetooth") : NULL; /* NULL: line2_text counts */
	if (!st->running && r->error >= 3 && GetSessionAge() - r->error_at < ERR_SHOW)
		return r->error == 5 ? L("Bluetooth выключен", "Bluetooth is off")
			   : r->error == 4 ? L("Занято эльфом bt-pan", "Busy: bt-pan elf") : L("Bluetooth занят", "Bluetooth busy");
	if (r->error && (st->running || GetSessionAge() - r->error_at < ERR_SHOW))
		return r->error == 2 ? L("Нет памяти", "No memory") : L("Нет связи", "No connection");
	if (!st->running && !r->addr_ok) return L("Устройство не выбрано", "No device selected");
	if (!st->running) return NULL; /* the device's name */
	switch (st->state) {
		case BT_PANU_STATE_STARTING:
		case BT_PANU_STATE_CONNECTING: return L("Подключение...", "Connecting...");
		case BT_PANU_STATE_CONNECTED: return st->online ? L("Подключено", "Connected") : L("Получение IP...", "Getting IP...");
		case BT_PANU_STATE_STOPPING: return st->link_up ? L("Отключение...", "Disconnecting...") : L("Отмена...", "Cancelling...");
		default: return L("Ожидание...", "Waiting...");
	}
}

static void fmt_bytes(char *b, int size, uint32_t v) {
	if (v < (10u << 20))
		snprintf(b, size, "%uK", (unsigned)((v + 1023u) >> 10));
	else
		snprintf(b, size, "%uM", (unsigned)(v >> 20));
}

/* item 1's line 2; returns whether line 1 is "Disconnect" (a session, or reconnecting) */
static bool line2_text(struct res *r, char *b, int size) {
	APP_STATUS st;
	const char *s;

	app_status(r, &st);
	s = status_text(r, &st);
	if (st.running && st.online) {
		char rx[12], tx[12];
		uint32_t t;

		if (!online_since) /* set by the session when it went online (sess.c netif_connected) */
			online_since = GetSessionAge() | 1;
		t = (GetSessionAge() - online_since) * 60u / 13001u; /* 4.615 ms ticks */
		fmt_bytes(rx, sizeof(rx), st.rx);
		fmt_bytes(tx, sizeof(tx), st.tx);
		if (t < 3600u) /* traffic first: the line does not scroll */
			snprintf(b, size, "%s/%s %u:%02u", rx, tx, (unsigned)(t / 60u), (unsigned)(t % 60u));
		else
			snprintf(b, size, "%s/%s %u:%02u:%02u", rx, tx, (unsigned)(t / 3600u), (unsigned)(t / 60u % 60u),
					 (unsigned)(t % 60u));
		return true;
	}
	if (s)
		snprintf(b, size, "%s", s);
	else if (!st.running && st.retry_in)
		snprintf(b, size, L("Повтор через %u с", "Retry in %u s"), st.retry_in);
	else /* the device's BT name (UTF-8 too) */
		snprintf(b, size, "%s", r->cfg.name[0] ? r->cfg.name : "?");
	return st.running || r->want;
}

/* everything our menu shows: item 1's line 2, its line 1, the two switches */
static void menu_state(struct res *r, char *b, int size) {
	bool stop = line2_text(r, b, size - 4);
	int n = strlen(b);

	b[n++] = stop ? 'D' : 'C';
	b[n++] = '0' + (r->cfg.flags & 3);
	b[n] = 0;
}

/* line 1 of item 1 from menu_state's marker */
static void conn_text(struct res *r, const char *state) {
	set_text(TXT_CONN, state[strlen(state) - 2] == 'D' ? L("Отключить", "Disconnect") : L("Подключить", "Connect"));
	(void)r;
}

static struct res *menu_res(void *gui) {
	void **up = MenuGetUserPointer(gui);

	return up ? up[0] : NULL;
}

/* our menu is the top GUI */
static void *our_menu(struct res *r) {
	GUI *g = GetTopGUI();

	return g && g->definition == (void *)FW_ML_MENU_DESC && menu_res(g) == r ? g : NULL;
}

static void ui_tick(GBSTMR *t) {
	struct res *r = RES_OF_TIMER(t);
	char b[64];
	void *g;

	if (!r->sm_open) {
		shown[0] = 0;
		return; /* opened again: that restarts us */
	}
	menu_state(r, b, sizeof(b));
#ifdef PAN_EMU_TEST
	if ((g = our_menu(r))) /* line 2's diagnostics change by themselves: ask every tick */
#else
	if (strcmp(b, shown) && (g = our_menu(r)))
#endif
	{
		conn_text(r, b);
		Menu_SetItemCountDyn(g, GetMenuItemCount(g)); /* asks the texts again -> shown */
	}
	GBS_StartTimerProc(&r->ui_timer, UI_POLL, ui_tick);
}

static void ui_watch(struct res *r) {
	if (!IsTimerProc(&r->ui_timer))
		GBS_StartTimerProc(&r->ui_timer, UI_POLL, ui_tick);
}

/* after our select: the next tick at once (a timer, so the menu's key handler has returned) */
static void ui_now(struct res *r) {
	if (IsTimerProc(&r->ui_timer))
		GBS_StopTimer(&r->ui_timer);
	GBS_StartTimerProc(&r->ui_timer, 1, ui_tick);
}

/* item 1: line 1 is the LGP text, read with line 2 -> set it here first (the builder asks line 1 first,
 * so it is set one refresh late only if the state changed in between; the tick asks again then) */
static int conn_line2(void *gui, void *ws) {
	struct res *r = menu_res(gui);

	if (!r)
		return 0;
	menu_state(r, shown, sizeof(shown));
#ifdef PAN_EMU_TEST
	{
		/* emulator diagnostics instead of the text (the line does not scroll): state letter, idle CSM on
		 * the resident descriptor copy (1; 2 = copy differs from flash), process 0x1B00 (1 ours, 2 not
		 * ours) + 4 if the elf's 0x1A00 exists, malloc's bytes in use and blocks (firmware counters FW_HEAP_STATS +30/+38) */
		char b[64];
		CSM_RAM *c;
		unsigned idle = 0, i, proc = 0;
		APP_STATUS st;
		char *p = GetGBSProcAddress(PAN_CEPID);
		const volatile uint32_t *h = (const volatile uint32_t *)FW_HEAP_STATS;

		for (c = CSM_root()->csm_q->csm.first; c; c = c->next)
			if (c->constr == (void *)r->idle_desc && r->idle_desc[0] == FW_IDLE_ONMSG) {
				idle = 1;
				for (i = 1; i < 10; ++i)
					if (r->idle_desc[i] != ((const uint32_t *)FW_IDLE_DESC)[i])
						idle = 2;
			}
		if (p)
			proc = *(struct res **)(p + 0x3C) == r ? 1 : 2;
		if (GetGBSProcAddress(ELF_CEPID))
			proc += 4;
		app_status(r, &st);
		/* every ~2.4 s: malloc bytes in use, or "+" the bytes the last Connect added; then processes
		 * created and killed (mod 10) and the elf start result */
		snprintf(b, sizeof(b), (GetSessionAge() & 512) ? "%c%u%u +%d %u%u%u" : "%c%u%u %d %u%u%u",
				 st.running ? (st.online ? 'O' : 'C') : r->error ? 'E' + r->error : 'D', idle, proc,
				 (GetSessionAge() & 512) ? r->emu_conn : (int)h[0x30 / 4], r->emu_made % 10, r->emu_killed % 10,
				 r->emu_elf);
		ws_text(ws, b);
	}
#else
	{
		char b[64];

		line2_text(r, b, sizeof(b));
		ws_text(ws, b);
	}
#endif
	ui_watch(r);
	return 1;
}

static int on_off(void *gui, void *ws, unsigned flag, bool set_means_on) {
	struct res *r = menu_res(gui);
	bool on = r && !(r->cfg.flags & flag) != set_means_on;

	ws_text(ws, on ? L("Вкл", "On") : L("Выкл", "Off"));
	return 1;
}

static int auto_line2(void *gui, void *ws) {
	return on_off(gui, ws, PAN_CFG_AUTO, true);
}

static int recon_line2(void *gui, void *ws) {
	return on_off(gui, ws, PAN_CFG_NORECON, false);
}

#ifdef PAN_EMU_TEST
/* emulator test build only (pmb887x has no BT chip, so no device list): our item opens the stock
 * options menu of a made-up known device ("EmuPC", 00:11:22:33:44:55) */
static void emu_options(struct res *r) {
	uint32_t *dev = r->emu_dev;

	memset(dev, 0, sizeof(r->emu_dev));
	dev[0] = sizeof(r->emu_dev);
	memcpy((char *)dev + 4, "\x55\x44\x33\x22\x11\x00", 6);
	strcpy((char *)dev + 0xE, "EmuPC");
	((void (*)(int, int, int, void *, int, int, int, int))FW_BT_LOOKUP)(0, 0, 0, dev, 0, 0, 0, 0);
}

/* emulator: the bt-pan elf from 0:\ (0:, 4:, 1:, 5 levels deep), started as the explorer would (needs
 * ElfPack): it must start whatever the patch does (own process group) */
#define EMU_ELF_SELECT 9u /* the 10th select (after the scenario's 5 connect cycles) */
static int emu_find(char *out, const char *dir, int depth) {
	DIR_ENTRY *de = malloc(sizeof(*de));
	char mask[160];
	uint32_t err;
	int found = 0;

	if (!de)
		return 0;
	snprintf(mask, sizeof(mask), "%s\\*", dir);
	if (FindFirstFile(de, mask, &err)) {
		do {
			if (!strcmp(de->file_name, "bt-pan_ELKA.elf")) {
				snprintf(out, 160, "%s\\%s", dir, de->file_name);
				found = 1;
			} else if ((de->file_attr & FA_DIRECTORY) && depth < 5 && de->file_name[0] != '.') {
				char sub[160];

				snprintf(sub, sizeof(sub), "%s\\%s", dir, de->file_name);
				found = emu_find(out, sub, depth + 1);
			}
		} while (!found && FindNextFile(de, &err));
	}
	FindClose(de, &err);
	mfree(de);
	return found;
}

static void emu_elf(struct res *r) {
	char path[160];
	WSHDR *ws;

	r->emu_elf = 1;
	if (!(emu_find(path, "0:", 0) || emu_find(path, "4:", 0) || emu_find(path, "1:", 0)) || !(ws = AllocWS(160)))
		return;
	r->emu_elf = 2;
	str_2ws(ws, path, 159);
	r->emu_elf = 3 + ExecuteFile(ws, 0, 0);
	FreeWS(ws);
}
#endif

/* item 1: connect / disconnect (or stop reconnecting) */
static void conn_select(void *gui, void *x) {
	struct res *r = menu_res(gui);

	(void)x;
	if (!r)
		return;
#ifdef PAN_EMU_TEST
	unsigned n = r->emu_sel++;

	if (!n) { /* 1st: the options of a made-up device (to check it), then real selects */
		emu_options(r);
		return;
	}
	if (n == EMU_ELF_SELECT) {
		emu_elf(r);
		return;
	}
#endif
	if (r->s || r->want)
		app_user_disconnect(r);
	else if (!r->addr_ok)
		ShowMSG(1, TXT_HINT);
	else
		app_user_connect(r);
	ui_now(r); /* the tick shows the new state */
}

static void flag_select(void *gui, unsigned flag) {
	struct res *r = menu_res(gui);

	if (!r)
		return;
	app_set_flags(r, r->cfg.flags ^ flag);
	ui_now(r);
}

static void auto_select(void *gui, void *x) {
	(void)x;
	flag_select(gui, PAN_CFG_AUTO);
}

static void recon_select(void *gui, void *x) {
	(void)x;
	flag_select(gui, PAN_CFG_NORECON);
}

static void menu_closed(void *user) {
	((struct res *)user)->sm_open = false;
}

/* Bluetooth sett. > "BT internet": our menu, built as the stock Settings submenus are (FUN_a06ff67a with an
 * item array; ours is in the resident block). Its user pointer +0 = r. */
static void set_select(MX_ITEM *it, void *dev, void *gui) {
	struct res *r = it->user;
	char b[64];

	(void)dev, (void)gui;
	menu_state(r, b, sizeof(b));
	conn_text(r, b);
	r->sm_open = true;
	FW_ML_BUILD_F(r->sm_hdr, r->sm, r, menu_closed, SM_ITEMS, 0, 0, NULL);
	ui_watch(r);
}

static void set_text_cb(MX_ITEM *it, void *dev, void *ws) {
	(void)it, (void)dev;
	ws_text(ws, L("Интернет по BT", "BT internet"));
}

#ifdef FW_S75V52
/* S75: every Bluetooth sett. item has a second line (its state); ours shows the connection's */
static void set_line2_cb(MX_ITEM *it, void *ws) {
	char b[40];

	line2_text(it->user, b, sizeof(b));
	ws_text(ws, b);
}
#define SET_LINE2 .line2 = set_line2_cb,
#else
#define SET_LINE2
#endif

/* ------------------------------------------------------------------ Known devices -> Options */

static int opt_check(MX_ITEM *it, void *dev) {
	struct res *r = it->user;
	uint8_t mac[6];

	return r->addr_ok && api->dev_mac(dev, mac) && !memcmp(mac, r->cfg.mac, 6);
}

static void opt_text(MX_ITEM *it, void *dev, void *ws) {
	(void)it, (void)dev;
	ws_text(ws, L("Для интернета", "Use for internet"));
}

/* only one device has it: the settings file holds one address */
static void opt_select(MX_ITEM *it, void *dev, void *gui) {
	struct res *r = it->user;
	uint8_t mac[6];
	const char *name = "";

	(void)gui;
	if (!api->dev_mac(dev, mac))
		return;
	if (opt_check(it, dev))
		memset(mac, 0, sizeof(mac)); /* unchecked: no device */
	else
		name = api->dev_name(dev);
	if (r->s)
		app_disconnect(r); /* it was for the old choice */
	app_set_peer(r, mac, name);
}

int ui_init(struct res *r) {
	static const MX_ITEM set_item = {.menu = MX_BT_SETTINGS, .after = -1 /* last */, .text = set_text_cb, SET_LINE2 .select = set_select};
	static const MX_ITEM opt_item = {.menu = MX_BT_OPTIONS, .after = 6 /* "Use as audio" */, .text = opt_text,
									 .check = opt_check, .select = opt_select};
	static const ML_ITEM sm[SM_ITEMS] = {
		{TXT_CONN, TXT_CONN, NO_LGP, 6, conn_select, conn_line2, NULL, MENU_FLAG2, 0},
		{TXT_AUTO, TXT_AUTO, NO_LGP, 0x0F, auto_select, auto_line2, NULL, MENU_FLAG2, 0},
		{TXT_RECON, TXT_RECON, NO_LGP, 0x0F, recon_select, recon_line2, NULL, MENU_FLAG2, 0},
	};
	unsigned i;

	r->set_item = set_item; /* menuext links them: RAM */
	r->opt_item = opt_item;
	r->set_item.user = r->opt_item.user = r;
	for (i = 0; i < SM_ITEMS; ++i)
		r->sm[i] = sm[i];
	for (i = 0; i < 5; ++i) /* Settings > Connectivity's header: its rectangle and icon, our title */
		r->sm_hdr[i] = ((const uint32_t *)FW_CONN_HDR)[i];
	r->sm_hdr[3] = TXT_TITLE;
	/* the firmware keeps a copy of the text: this language at boot. TXT_CONN gets room for both texts
	 * (set_text rewrites the copy). */
	if (!(api = menuext()) || !add_text(TXT_HINT, L("Отметьте устройство: Известные устройства > Функции > Для интернета",
								   "Mark a device: Known devices > Options > Use for internet")))
		return 0; /* no menuext patch: no way to use it */
	add_text(TXT_TITLE, L("Интернет по BT", "BT internet"));
	add_text(TXT_CONN, "                ");
	add_text(TXT_AUTO, L("Автоподключение", "Auto-connect"));
	add_text(TXT_RECON, L("Переподключение", "Reconnect"));
#ifdef HOSTNET
	/* el71-native: the link is the runner's host network; no "Use for internet" in Known devices > Options
	 * (the Bluetooth device menus stay stock: real BT is used for file transfer) */
	return api->add(&r->set_item);
#else
	return api->add(&r->set_item) && api->add(&r->opt_item);
#endif
}
