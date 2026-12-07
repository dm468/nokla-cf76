/* hostlink.c - el71-native (netfw): the bt_panu transport API over the runner's host network instead of
 * Bluetooth. The runner (runner/src/hostnet.c) binds three HLE slots at fixed addresses; frames are the same
 * BNEP general frames bt_pan_netif builds and parses (type 0 + Ethernet header + payload), the runner is the
 * "NAP": it answers ARP for the gateway and NATs IPv4 (TCP/UDP) through host sockets.
 *
 * No static RAM (code runs from flash): state lives in the session's struct bt_panu (only a few fields used).
 * The receive poll is a GBS timer in the BTPAN process: 1 tick while traffic flows, HN_IDLE_TICKS when idle
 * (numbers and reasons at HN_FAST_TICKS). */
#include "fwapi.h"
#include "bt_panu.h"

#include <stddef.h>
#include <string.h>

#include "bnep.h"

#define container_of(ptr, type, member) ((type *)((char *)(ptr) - offsetof(type, member)))

#define HN_SLOT(n) (0x0F000000u + 8u * (n))
#define hn_tx ((int (*)(const void *, unsigned))HN_SLOT(400))
#define hn_rx ((int (*)(void *, unsigned))HN_SLOT(401))
#define hn_ctl ((int (*)(unsigned, unsigned))HN_SLOT(402))
#define HN_CTL_UP 0  /* -> 1: the host network is on */
#define HN_CTL_DROP 2 /* arg = length: ENIP had no receive buffer, the frame was dropped */
#define HN_CTL_POLLDEAD 3 /* arg = poll count: the receive poll timer had stopped and was restarted */
#define HN_CTL_STATUS 4   /* arg = u32[6]: polls, frames taken, IP bytes in, IP bytes out, module flags, registered */

#define HN_BURST 16u        /* packets per poll */
/* The runner delivers the 4.615 ms TDMA tick to the firmware anyway (216/s, the guest wakes for it), so a
 * poll per tick costs one timer callback + one HLE call. Every tick while traffic flows and for ~5 s after
 * (interactive browsing: the next request usually comes within seconds), then every 2nd tick (~9 ms):
 * the first answer after a pause is not held back ~25 ms on average as with the old 11-tick idle poll. */
#define HN_FAST_TICKS 1u
#define HN_IDLE_TICKS 2u
#define HN_FAST_POLLS 1080u /* ~5 s of per-tick polling after the last packet */

static const uint8_t hn_local_mac[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x02};
static const uint8_t hn_peer_mac[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x01};

static void hn_poll(GBSTMR *timer);

static void hn_arm(struct bt_panu *panu) {
	if (panu->state != BT_PANU_STATE_CONNECTED)
		return;
	GBS_StartTimerProc(&panu->rx_timer, panu->rx_follow_idle < HN_FAST_POLLS ? HN_FAST_TICKS : HN_IDLE_TICKS, hn_poll);
}

/* frames from the host into the stack (NETFW process only): up to HN_BURST, returns how many */
static unsigned hn_drain(struct bt_panu *panu) {
	unsigned i;
	int n;

	for (i = 0; i < HN_BURST && panu->state == BT_PANU_STATE_CONNECTED; ++i) {
		n = hn_rx(panu->rx_buf, sizeof(panu->rx_buf));
		if (n <= 0)
			break;
		++panu->rx_calls;
		++panu->rx_drained;
		panu->config.cb->recv(panu, panu->rx_buf, (size_t)n, panu->config.user_data);
	}
	return i;
}

static void hn_poll(GBSTMR *timer) {
	struct bt_panu *panu = container_of(timer, struct bt_panu, rx_timer);

	++panu->rx_polls;
	if (hn_drain(panu))
		panu->rx_follow_idle = 0;
	else if (panu->rx_follow_idle < HN_FAST_POLLS)
		++panu->rx_follow_idle;
	hn_arm(panu);
}

/* NETFW process, every 5 s (rx_watch): the runner keeps the last one for its "guest never acked" diagnostics */
void hn_status(const uint32_t *st) {
	hn_ctl(HN_CTL_STATUS, (unsigned)st);
}

void hn_rx_dropped(unsigned len) {
	hn_ctl(HN_CTL_DROP, len);
}

void bt_panu_init(struct bt_panu *panu, const struct bt_panu_config *config) {
	memset(panu, 0, offsetof(struct bt_panu, rx_ring));
	panu->config = *config;
	memcpy(panu->config.peer_addr, hn_peer_mac, 6);
	memcpy(panu->local_addr, hn_local_mac, 6);
	panu->state = BT_PANU_STATE_IDLE;
}

/* BTPAN (MSG_INIT) */
int bt_panu_start(struct bt_panu *panu) {
	if (hn_ctl(HN_CTL_UP, 0) != 1)
		return -1;
	panu->state = BT_PANU_STATE_CONNECTED;
	panu->setup_accepted = true;
	panu->rx_follow_idle = 0;
	if (panu->config.cb && panu->config.cb->connected)
		panu->config.cb->connected(panu, panu->config.user_data);
	hn_arm(panu);
	return 0;
}

void bt_panu_handle_bta_msg(struct bt_panu *panu, GBS_MSG *msg) {
	(void)panu;
	(void)msg;
}

/* any process (ENIP's run, BTPAN): one frame to the host */
int bt_panu_send(struct bt_panu *panu, const uint8_t *data, size_t len) {
	if (panu->state != BT_PANU_STATE_CONNECTED)
		return 0;
	return hn_tx(data, (unsigned)len) > 0;
}

void bt_panu_stop(struct bt_panu *panu) {
	if (IsTimerProc(&panu->rx_timer))
		GBS_StopTimer(&panu->rx_timer);
	panu->state = BT_PANU_STATE_IDLE;
}

bool bt_panu_is_stopped(const struct bt_panu *panu) {
	return panu->state == BT_PANU_STATE_IDLE;
}

int bt_panu_deinit(struct bt_panu *panu) {
	(void)panu;
	return 0;
}

unsigned bt_panu_tx_free(void) {
	return 16;
}

uint32_t bt_panu_rx_count(void) {
	struct sess *s = sess();

	return s ? s->panu.rx_calls : 0;
}

/* NETFW process, every 1 s (pan_lman_poll) and 5 s (rx_watch): the poll timer must be alive. IsTimerProc also
 * says yes for a timer that fired and was not started again, so check that polls happened since the last call;
 * if not, the timer is dead: start it again (and drain now). */
void bt_panu_rx_guard(struct bt_panu *panu) {
	uint32_t now = GetSessionAge();

	if (panu->state != BT_PANU_STATE_CONNECTED)
		return;
	if (now - panu->rx_guard_at < 108u) /* ~0.5 s since the last check: too soon to tell */
		return;
	panu->rx_guard_at = now;
	if (panu->rx_polls == panu->rx_polls_seen) {
		if (IsTimerProc(&panu->rx_timer))
			GBS_StopTimer(&panu->rx_timer);
		hn_ctl(HN_CTL_POLLDEAD, panu->rx_polls);
		hn_drain(panu);
		panu->rx_follow_idle = 0;
		hn_arm(panu);
	}
	panu->rx_polls_seen = panu->rx_polls;
}

/* NETFW process, after ENIP's sends ran (MSG_TX) and on MSG_RX: take what the host has right away too */
void bt_panu_rx_event(struct bt_panu *panu) {
	if (panu->state == BT_PANU_STATE_CONNECTED && hn_drain(panu))
		panu->rx_follow_idle = 0;
}

void bt_panu_rx_kick(struct bt_panu *panu) {
	bt_panu_rx_event(panu);
	bt_panu_rx_guard(panu);
}

#ifdef PAN_LOG
void bt_panu_dbg_line(struct bt_panu *panu, char *b, unsigned n) {
	(void)panu;
	if (n)
		b[0] = 0;
}
#endif
