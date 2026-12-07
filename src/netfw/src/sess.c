/* bt-pan-fw session image: the bt-pan elf's main.c session logic (connect, RX watchdog, teardown) over
 * the session block (fwapi.h). Runs from flash (XIP) or from its heap copy (_RAM variant); entered
 * only through img_hdr (main.c) and the firmware callbacks it registers, all of which are gone when
 * finish_stop posts MSG_FREE. */
#include <swilib.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "fwapi.h"
#include "config.h"

void hn_status(const uint32_t *st); /* hostlink.c (el71-native) */

#define CONN_OPEN_S 20u /* no open event: give up */
#define CONN_IP_S 40u   /* channel open, no address yet */
#define WATCH_TICKS (5u * 216u)

static void begin_shutdown(void);
static void finish_stop(GBSTMR *timer);

static void fail(void) {
	PLOG("session failed (state %d, link_up %d, %u s)", sess()->panu.state, sess()->link_up, sess()->conn_secs);
	res()->error = 1;
	res()->error_at = GetSessionAge();
}

/* BTPAN: the receive poll must keep running (pan_lman_poll 1 s, rx_watch) */
static void rx_guard(void) {
	struct sess *s = sess();

	if (s && !s->stopping && GBS_GetCurCepid() == PAN_CEPID)
		bt_panu_rx_guard(&s->panu);
}

static uint32_t pan_server_ip(struct sess *s) {
	static const uint8_t peer_ipv4[4] = BT_PAN_PEER_IPV4;
	uint32_t ip;

	if (s->netif.dhcp_server_id)
		return s->netif.dhcp_server_id;
	memcpy(&ip, peer_ipv4, sizeof(ip));
	return ip;
}

#ifdef PAN_LOG
/* "t" lines, every watch tick: CPU load/clock and free RAM (firmware), the tick's real interval, and per kind of
 * BTPAN work: n = count, busy = total ms, max = longest us, wait = average/longest us from post to start */
static void dbg_tstat_line(const char *name, struct pan_tstat *t) {
	if (!t->n)
		return;
	PLOG("t %s n %u busy %u ms avg %u max %u us | wait avg %u max %u us", name, (unsigned)t->n, (unsigned)(t->us / 1000u),
		 (unsigned)(t->us / t->n), (unsigned)t->max_us, (unsigned)(t->wait_us / t->n), (unsigned)t->wait_max_us);
	memset(t, 0, sizeof(*t));
}

static void dbg_timings(struct sess *s) {
	static const char *const names[4] = {"rx", "tx", "bta", "other"};
	uint32_t now = PAN_STM();
	unsigned i;

	PLOG("t cpu %u%% %u MHz, ram free %u, tick %u ms", (unsigned)GetCPULoad(), (unsigned)GetCPUClock(),
		 (unsigned)GetFreeRamAvail(), s->dbg_tick ? pan_stm_us(now - s->dbg_tick) / 1000u : 0u);
	s->dbg_tick = now;
	for (i = 0; i < 4; ++i)
		dbg_tstat_line(names[i], &s->dbg_msg[i]);
	dbg_tstat_line("bt write", &s->panu.dbg_send);
}
#endif

/* RX watchdog (BTPAN, every 5 s), as in the elf: nothing from the PC for 10 s -> ARP probe;
 * 20 s -> kick the receive path */
static void rx_watch(GBSTMR *timer) {
	struct sess *s = sess();
	uint32_t count;

	(void)timer;
	PAN_HB(HB_T_WATCH);
	count = bt_panu_rx_count();
	if (s->stopping || !s->netif.registered)
		return;
	rx_guard();
	if (count != s->watch_last) {
		s->watch_last = count;
		s->watch_idle = 0;
	} else {
		++s->watch_idle;
	}
	if (s->watch_idle >= 2)
		PLOG("rx watch: idle %u x 5 s (rx count %u)", s->watch_idle, (unsigned)count);
#ifdef PAN_LOG
	{
		char d[120];
		ENIP_MODULE *m = &s->netif.module;
		bt_panu_dbg_line(&s->panu, d, sizeof(d));
		PLOG("w%u %s", s->watch_idle, d);
		PLOG("w%u ip rx %u tx %u B, %u/%u B/s, online %u s", s->watch_idle, (unsigned)s->rx_bytes,
			 (unsigned)s->tx_bytes, (unsigned)(s->rx_bytes - s->dbg_rx_last) / 5u, (unsigned)(s->tx_bytes - s->dbg_tx_last) / 5u,
			 (unsigned)((GetSessionAge() - res()->online_since) * 60u / 13001u));
		s->dbg_rx_last = s->rx_bytes;
		s->dbg_tx_last = s->tx_bytes;
		PLOG("w%u ip tx %u B posted %d/%u run %u queued %d retry %u", s->watch_idle, (unsigned)bt_pan_tx_bytes,
			s->netif.tx_posted, (unsigned)m->is_run_posted, (unsigned)m->is_running, m->port.packets_queue.first != 0,
			s->netif.tx_retry_len);
		dbg_timings(s);
	}
#endif
	/* el71-native: our ENIP module must stay up (ENIP drops input on a module without the active flags) */
	if ((s->netif.module.flags & 0xc0u) != 0xc0u) {
		PLOG("rx watch: module flags %X -> up again", s->netif.module.flags);
		s->netif.module.flags |= 0xc0u;
	}
	{
		uint32_t st[6] = {s->panu.rx_polls, s->panu.rx_calls, s->rx_bytes, s->tx_bytes, s->netif.module.flags,
						  s->netif.registered};
		hn_status(st);
	}
	if (s->watch_idle >= 2)
		bt_pan_netif_arp_probe(&s->netif, pan_server_ip(s));
	if (s->watch_idle == 4)
		bt_panu_rx_kick(&s->panu);
	GBS_StartTimerProc(&s->watch_timer, WATCH_TICKS, rx_watch);
}

static void netif_connected(struct bt_pan_netif *n) {
	struct sess *s = sess();

	(void)n;
	PLOG("online: ip %u.%u.%u.%u", (unsigned)(s->netif.config.local_ip & 255), (unsigned)(s->netif.config.local_ip >> 8 & 255),
		 (unsigned)(s->netif.config.local_ip >> 16 & 255), (unsigned)(s->netif.config.local_ip >> 24));
	s->watch_last = bt_panu_rx_count();
	s->watch_idle = 0;
	res()->online_since = GetSessionAge() | 1; /* the menu's "connected m:ss" counts from here (0 = unknown) */
	GBS_StartTimerProc(&s->watch_timer, WATCH_TICKS, rx_watch);
}

/* the link went away by itself (out of range, PC closed it, open failed) */
static void netif_disconnected(struct bt_pan_netif *n) {
	struct sess *s = sess();

	(void)n;
	PLOG("link gone (stopping %d, link_up %d)", s->stopping, s->link_up);
	if (!s->stopping && !s->link_up && !res()->error)
		fail(); /* the open failed */
	begin_shutdown();
}

/* BTPAN, 1 s from MSG_INIT until the address is there: start/open failures that the stack reports
 * by leaving the state IDLE, and connects that never get an answer */
static void conn_watch(GBSTMR *timer) {
	struct sess *s = sess();

	(void)timer;
	PAN_HB(HB_T_CONN);
	if (s->stopping || s->netif.registered)
		return;
	if (s->panu.state == BT_PANU_STATE_CONNECTED)
		s->link_up = true;
	++s->conn_secs;
	PLOG("wait %u s: bt state %d, link_up %d, setup sent %u ok %d, dhcp %d, rx %u", s->conn_secs, s->panu.state,
		 s->link_up, s->panu.setup_attempts, s->panu.setup_accepted, s->netif.dhcp_state, (unsigned)bt_panu_rx_count());
	if (s->panu.state == BT_PANU_STATE_IDLE || s->conn_secs >= (s->link_up ? CONN_IP_S : CONN_OPEN_S)) {
		fail();
		begin_shutdown();
		return;
	}
	GBS_StartTimerProc(&s->conn_timer, 216, conn_watch);
}

static void begin_shutdown(void) {
	struct sess *s = sess();

	if (s->stopping)
		return;
	PLOG("shutdown (bt state %d, online %d)", s->panu.state, s->netif.registered);
	PAN_HB(HB_STOP);
	s->stopping = true;
	if (s->panu.state == BT_PANU_STATE_CONNECTED)
		s->link_up = true;
	if (IsTimerProc(&s->conn_timer))
		GBS_StopTimer(&s->conn_timer);
	if (IsTimerProc(&s->watch_timer))
		GBS_StopTimer(&s->watch_timer);
	bt_pan_netif_stop(&s->netif); /* ENIP driver, LMAN hooks/contexts, PDP DNS */
	bt_panu_stop(&s->panu);
	GBS_StartTimerProc(&s->finalize_timer, 22, finish_stop);
}

/* until the L2CAP channel and the ACL link are down and the accessor/SDev apps are released; then
 * main.c frees the session (and this image's copy) from the process's message loop */
static void finish_stop(GBSTMR *timer) {
	struct sess *s = sess();

	(void)timer;
	PAN_HB(HB_T_FINAL);
	if (!bt_panu_is_stopped(&s->panu)) {
		GBS_StartTimerProc(&s->finalize_timer, 22, finish_stop);
		return;
	}
	PLOG("stopped: L2CAP/ACL down");
	if (bt_panu_deinit(&s->panu)) {
		GBS_StartTimerProc(&s->finalize_timer, 216, finish_stop);
		return;
	}
	GBS_SendMessage(PAN_CEPID, MSG_FREE, 0, 0, 0);
}

static const struct bt_pan_netif_config netif_template = {
	.mtu = BT_PAN_MTU,
	.bearer_id = BT_PAN_BEARER_ID,
	.driver_bearer = BT_PAN_DRIVER_BEARER,
	.iface_index = BT_PAN_IFACE_INDEX,
	.connected = netif_connected,
	.disconnected = netif_disconnected,
	.tx_cepid = PAN_CEPID,
	.tx_message = MSG_TX,
};

/* MMI: the session block is zeroed */
static void start(void) {
	static const uint8_t local_ipv4[4] = BT_PAN_LOCAL_IPV4;
	static const uint8_t dns1_ipv4[4] = BT_PAN_DNS1_IPV4;
	static const uint8_t dns2_ipv4[4] = BT_PAN_DNS2_IPV4;
	struct sess *s = sess();
	struct bt_panu_config *pc = &s->panu_config;

	pc->owner_cepid = PAN_CEPID;
	pc->message_id = MSG_BTA;
	pc->rx_message = MSG_RX;
	pc->rx_yield = &s->netif.tx_posted;
	pc->rx_mtu = BT_PANU_RX_MTU;
	pc->tx_mtu = BT_PANU_TX_MTU;
	pc->cb = &bt_pan_netif_cb;
	pc->user_data = &s->netif;
	memcpy(pc->peer_addr, res()->cfg.mac, 6);
	s->netif_config = netif_template;
	memcpy(&s->netif_config.local_ip, local_ipv4, sizeof(s->netif_config.local_ip));
	memcpy(&s->netif_config.dns1, dns1_ipv4, sizeof(s->netif_config.dns1));
	memcpy(&s->netif_config.dns2, dns2_ipv4, sizeof(s->netif_config.dns2));
	bt_panu_init(&s->panu, pc);
	bt_pan_netif_init(&s->netif, &s->netif_config);
	GBS_SendMessage(PAN_CEPID, MSG_INIT, 0, 0, 0);
}

/* BTPAN */
static void message(GBS_MSG *msg) {
	struct sess *s = sess();
#ifdef PAN_LOG
	unsigned id = GBS_MSG_ID(msg->msg), k = id == MSG_RX ? 0 : id == MSG_TX ? 1 : id == MSG_BTA ? 2 : 3;
	uint32_t posted = 0, t0 = PAN_STM();

	if (k == 0) {
		posted = s->panu.dbg_rx_posted;
		s->panu.dbg_rx_posted = 0;
	} else if (k == 1) {
		posted = s->netif.dbg_tx_posted;
		s->netif.dbg_tx_posted = 0;
	}
#endif

	switch (GBS_MSG_ID(msg->msg)) {
		case MSG_RX:
			bt_panu_rx_event(&s->panu);
			break;
		case MSG_TX:
			bt_pan_netif_tx_event(&s->netif);
			bt_panu_rx_event(&s->panu); /* el71-native: replies are often there already */
			break;
		case MSG_INIT:
			s->conn_secs = 0;
			PLOG("session start");
			if (bt_panu_start(&s->panu) < 0) {
				fail();
				begin_shutdown();
			} else {
				GBS_StartTimerProc(&s->conn_timer, 216, conn_watch);
			}
			break;
		case MSG_BTA:
			PAN_HB(HB_BTA);
			bt_panu_handle_bta_msg(&s->panu, msg);
			PAN_HB(HB_BTA | HB_AFTER);
			/* accessor events are long GBS messages owned by the receiver */
			GBS_DestroyMessage(msg);
			break;
		case MSG_STOP:
			PLOG("stop requested");
			begin_shutdown();
			break;
		default:
			break;
	}
#ifdef PAN_LOG
	pan_tstat_add(&s->dbg_msg[k], posted, t0, PAN_STM());
#endif
}

__attribute__((section(".img_hdr"), used)) const IMG_HDR img_hdr = {
	.magic = IMG_MAGIC,
	.version = IMG_VERSION,
	.start = start,
	.message = message,
	.rx_guard = rx_guard,
};
