/* bt-pan-fw: what the flash part (main.c, ui.c, pan_lman.c: always run from flash) and the session
 * image (sess.c + the BT/BNEP/IP core) share.
 *
 * Code never has static RAM: the flash part and the image are linked with no .data/.bss.
 *   - the resident block (struct res): malloc'ed once at boot, a few hundred bytes: settings, the menu
 *     items, the idle descriptor copy, the LMAN hook state (hooks of other processes may still run
 *     through it after a session), the RAM veneers. Its address is the text of our dynamic LGP
 *     TXT_MARK ("A8xxxxxx", 8 hex digits): the firmware keeps a copy of the text until reboot, so
 *     res_find() reads it back from the dynamic LGP table (any process, any time). The menu
 *     callbacks get it from MX_ITEM.user, the UI timer from its GBSTMR.
 *   - the BTPAN process 0x1B00 (own group 0x1B, not the bt-pan elf's 0x1A00, so the elf always starts):
 *     created on Connect with handler = res->tramp and killed when the session block is freed. While it
 *     exists, res() = its handler (one GBS lookup: the hot path of the session code).
 *   - the session block (struct sess): malloc'ed on Connect, freed by the BTPAN process (MSG_FREE)
 *     once the teardown is complete; res->s is NULL while idle.
 *   - the session image (IMG_HDR): runs from flash (default, XIP) or, in the _RAM variant, is copied
 *     to the heap with the session and freed with it.
 */
#ifndef FWAPI_H
#define FWAPI_H

#include <swilib.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "fw.h"
#include "menuext.h"
#include "bt_panu.h"
#include "bt_pan_netif.h"
#include "pan_lman.h"

#define IMG_MAGIC 0x31465042u /* "BPF1" */
#define IMG_VERSION 5u
#define RES_MAGIC 0x31534552u /* "RES1" */

/* Our GBS process: its own group (no firmware PGROUP in flash uses 0x1B; the bt-pan elf uses 0x1A00).
 * The elf and the patch can both be loaded; only one owns the BT PAN link at a time (link_busy). */
#define PAN_GROUP 0x1Bu
#define PAN_CEPID 0x1B00u
#define ELF_CEPID 0x1A00u /* the bt-pan elf's process */

/* BTPAN messages (ids as in the elf) */
#define MSG_INIT 0x6b4du
#define MSG_BTA 0x6b4eu
#define MSG_STOP 0x6b4fu
#define MSG_RX 0x6b57u
#define MSG_TX 0x6b58u
#define MSG_CALL 0x6b5au /* app_subproc: submess = function, data0/data1 = its arguments */
#define MSG_FREE 0x6b5bu /* the session is down: free it (and the RAM image) */

/* Texts with no stock LGP: the firmware's dynamic LGP table (60 slots of {id, type, ptr}; GetLangMesIntoWS
 * looks up ids >= 0x7FFFBFFF there). No firmware literal uses 0x7FFFD0A0..0x7FFFD0A7 (tools/mkvkp.py). */
#define TXT_MARK 0x7FFFD0A0  /* "loaded this boot" (empty text; the table is rebuilt at boot) */
#define TXT_HINT 0x7FFFD0A1  /* message box "choose a device first" */
#define TXT_TITLE 0x7FFFD0A2 /* Settings item + our menu's title "BT internet" */
#define TXT_CONN 0x7FFFD0A3  /* our menu, item 1: "Connect"/"Disconnect" (the firmware's copy is rewritten) */
#define TXT_AUTO 0x7FFFD0A4  /* item 2: "Connect at power-on" */
#define TXT_RECON 0x7FFFD0A5 /* item 3: "Reconnect if lost" */
/* (menuext uses 0x7FFFD0A8..AF) */

/* Settings file (written by MMI when the checkbox changes). Binary, 60 bytes. */
#define PAN_CFG_MAGIC 0x31434650u /* "PFC1" */
#define PAN_CFG_DIR "0:\\System"
#define PAN_CFG_PATH "0:\\System\\btpan.cfg"
typedef struct {
	uint32_t magic;
	uint8_t mac[6];  /* NAP (PC/phone) address, printed order; all 0 = none chosen */
	uint8_t flags;   /* PAN_CFG_AUTO, PAN_CFG_NORECON (0 = the defaults: no auto-connect, reconnect) */
	uint8_t pad;
	char name[48];   /* its BT name as the firmware has it (UTF-8) */
} PAN_CFG;
#define PAN_CFG_AUTO 1u    /* connect once the phone is on */
#define PAN_CFG_NORECON 2u /* do not reconnect when the link is lost (default: reconnect) */

/* the stock settings-menu builder's item (FUN_a06ff67a, 0x20 bytes) */
typedef struct {
	int lgp, lgp_alt, help;
	int type;                              /* softkeys: 6 = select, 0x0F = change */
	void (*select)(void *gui, void *x);
	int (*line2)(void *gui, void *ws);
	int (*enabled)(void *user);            /* 0: greyed */
	uint16_t feature, pad;
} ML_ITEM;
#define SM_ITEMS 3

/* what the link should do (the keeper timer in MMI acts on it) */
enum { WANT_NONE, WANT_ONCE, WANT_KEEP };

/* first in the session image */
typedef struct {
	uint32_t magic;
	uint32_t version;
	void (*start)(void);           /* MMI: res->s is set and zeroed: init the stacks, post MSG_INIT */
	void (*message)(GBS_MSG *msg); /* BTPAN: MSG_INIT/RX/TX/BTA/STOP while a session exists */
	void (*rx_guard)(void);        /* BTPAN, from pan_lman_poll */
} IMG_HDR;

/* the session block: everything that exists only while connecting/connected/disconnecting */
struct sess {
	struct bt_panu panu;           /* incl. the 32 KB receive ring */
	struct bt_pan_netif netif;
	struct bt_panu_config panu_config;
	struct bt_pan_netif_config netif_config;
	GBSTMR conn_timer, watch_timer, finalize_timer;
	volatile uint32_t rx_bytes, tx_bytes; /* IPv4 bytes */
	uint32_t watch_last;
	unsigned watch_idle, conn_secs;
	volatile bool link_up;         /* the L2CAP channel opened this attempt (stopping before = cancel) */
	volatile bool stopping;        /* teardown started */
#ifdef PAN_LOG
	uint32_t dbg_rx_last, dbg_tx_last; /* IP bytes at the previous watch tick (rates in the debug log) */
	uint32_t dbg_tick;                 /* STM at the previous watch tick */
	struct pan_tstat dbg_msg[4];       /* BTPAN messages: RX, TX (ENIP run), BTA, other */
#endif
};

/* the resident block */
struct res {
	uint32_t tramp[2];             /* BTPAN process handler: ARM ldr pc,[pc,#-4]; .word process_messages */
	uint32_t magic;
	struct sess *volatile s;       /* the session, NULL while idle */
	const IMG_HDR *volatile img;   /* its code */
	void *img_raw;                 /* RAM variant: the heap block holding the image copy */
	PAN_CFG cfg;
	bool addr_ok;                  /* cfg.mac is set */
	int patch;                     /* hooks_patch_state() at boot */
	volatile int error;            /* last attempt: 1 no connection, 2 no memory, 3 Bluetooth busy (another
	                                * app's SDev app 0x0F/0x05, or 0x1B00 is someone else's), 4 busy: the
	                                * bt-pan elf (0x1A00) holds the link, 5 Bluetooth is off; shown ERR_SHOW
	                                * from error_at */
	volatile uint32_t error_at;    /* GetSessionAge */
	uint32_t idle_desc[10];        /* the idle CSM's descriptor copy with the stock onMessage */
	PGROUP group;                  /* CreateICL's argument for our process group (the group stays: the
	                                * firmware has no way to delete one: KillGBSproc leaves it, FUN_a009501a) */
	struct pan_lman_state lm;
	/* keeper (main.c, MMI timer while the link is wanted or up): connect at power-on, reconnect */
	GBSTMR keep_timer;
	uint8_t want;                  /* WANT_* */
	bool was_running, had_link;    /* the keeper saw a session / it got an address */
	bool bt_off_stop;              /* the keeper stopped the session: the user switched Bluetooth off */
	uint32_t retry_at;             /* GetSessionAge of the next attempt (want and no session) */
	/* ui.c */
	const MX_API *api;
	MX_ITEM set_item, opt_item;
	ML_ITEM sm[SM_ITEMS];          /* our menu (the stock settings builder keeps pointers to them) */
	uint32_t sm_hdr[5];            /* its HEADER_DESC */
	bool sm_open;
	GBSTMR ui_timer;
	uint32_t online_since;
	char shown[64];                /* what our menu shows (line 2 of item 1 + the states) */
#ifdef PAN_LOG
	/* hang detector (debug build): BTPAN bumps hb on every message, timer and stage change (PAN_HB);
	 * the MMI keeper (main.c hang_check) logs the stage and the 0x1B task when hb stops moving */
	volatile uint32_t hb;
	volatile uint8_t hb_stage;     /* HB_*, | HB_AFTER once that call returned */
	volatile uint16_t hb_msg;      /* id of the message being handled */
	uint32_t hb_seen, hb_at;       /* MMI: hb at its last change, GetSessionAge then */
	uint32_t hb_sp, hb_sched;      /* MMI: the task's saved SP / scheduled count at the last report */
	uint8_t hb_reports, hb_dumps;
#endif
#ifdef PAN_EMU_TEST
	unsigned emu_sel, emu_made, emu_killed, emu_elf; /* selects, processes created / killed */
	int emu_conn;                  /* malloc bytes added by the last Connect (session, process, image) */
	uint32_t emu_dev[32];
#endif
};

/* the resident block from any process (main.c: the TXT_MARK text), NULL if not loaded */
__attribute__((long_call, const)) struct res *res_find(void);

/* the resident block in the session code and the BTPAN process: our process's handler is its first
 * word. Only while the process exists, i.e. while a session exists. */
static inline __attribute__((const)) struct res *res(void) {
	return (struct res *)*(uint32_t *)((char *)GetGBSProcAddress(PAN_CEPID) + 0x3C);
}
#define sess() (res()->s)

#ifdef PAN_LOG
/* hang detector stages: where BTPAN was last (set before each call that might block) */
enum {
	HB_IDLE, HB_MSG, HB_CALL, HB_ENIP_RUN, HB_ENIP_REL, HB_BT_WRITE, HB_BT_DELIVER, HB_RX_DRAIN, HB_RX_PKT,
	HB_ENIP_ALLOC, HB_ENIP_PORT, HB_GBS_SEND, HB_T_WATCH, HB_T_CONN, HB_T_FINAL, HB_T_TXRETRY, HB_T_RXPOLL,
	HB_T_LMAN, HB_LOG, HB_BTA, HB_STOP, HB_T_PANU, HB_LMAN, HB_N
};
#define HB_AFTER 0x80u
/* the resident block if this is BTPAN (and its process still exists), else NULL */
static inline struct res *pan_hb_res(void) {
	char *p;

	if (GBS_GetCurCepid() != PAN_CEPID || !(p = GetGBSProcAddress(PAN_CEPID)))
		return NULL;
	return (struct res *)*(uint32_t *)(p + 0x3C);
}
static inline void pan_hb(unsigned stage) {
	struct res *r = pan_hb_res();

	if (r) {
		r->hb_stage = (uint8_t)stage;
		r->hb++;
	}
}
#define PAN_HB(stage) pan_hb(stage)
#else
#define PAN_HB(stage) do { } while (0)
#endif

/* another installer's SDev app (0x0F server / 0x05 client): its open() is not firmware code (stock
 * stubs, Java's JSApi) -> the bt-pan elf (RAM) or something else holds the BT PAN link */
#ifdef HOSTNET
#define HOSTNET_ON 1
#else
#define HOSTNET_ON 0
#endif
static inline int link_busy(void) {
	void **apps = RamSDevApps();
	unsigned i;

	for (i = 0; i < 2; ++i) {
		const SDEV_APP *a = apps[i ? 0x05 : 0x0F];
		uint32_t f = a ? (uint32_t)a->open : 0;

		if (a && (f < 0xA0000000u || f >= FW_CODE_END))
			return 1;
	}
	return 0;
}

/* NULL unless our process exists (for callbacks of the firmware that might come late) */
static inline struct sess *sess_if_up(void) {
	char *p = GetGBSProcAddress(PAN_CEPID);
	const uint32_t *h = p ? *(const uint32_t **)(p + 0x3C) : NULL;

	return h && !((uint32_t)h & 3) && h[0] == 0xE51FF004u && ((const struct res *)h)->magic == RES_MAGIC ? ((struct res *)h)->s : NULL;
}

#endif
