#ifndef BT_PANU_H
#define BT_PANU_H

#include <swilib.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bt.h"

#define BT_PANU_RX_BUF_SIZE 0x700u
#ifdef HOSTNET
#define BT_PANU_RX_RING_SIZE 0x40u /* hostlink.c: no ring */
#else
#define BT_PANU_RX_RING_SIZE 0x8000u
#endif

enum bt_panu_state {
	BT_PANU_STATE_IDLE,
	BT_PANU_STATE_STARTING,
	BT_PANU_STATE_CONNECTING,
	BT_PANU_STATE_CONNECTED,
	BT_PANU_STATE_STOPPING,
};

struct bt_panu;

struct bt_panu_cb {
	void (*connected)(struct bt_panu *panu, void *user_data);
	/*
	 * data points into the bt_panu RX buffer and is valid only for the
	 * duration of the callback.
	 */
	void (*recv)(struct bt_panu *panu, const uint8_t *data, size_t len, void *user_data);
	void (*disconnected)(struct bt_panu *panu, void *user_data);
};

struct bt_panu_config {
	uint16_t owner_cepid;
	uint32_t message_id;
	uint32_t rx_message;     /* != 0: the stack callback posts this to owner_cepid on data
	                          * (call bt_panu_rx_event); 0: 5-tick poll timer (EL71) */
	const volatile int *rx_yield; /* != NULL and set: end the drain batch after the current
	                               * packet (an ENIP send is queued behind it in the same process) */
	uint8_t peer_addr[6];
	uint16_t rx_mtu;
	uint16_t tx_mtu;
	const struct bt_panu_cb *cb;
	void *user_data;
};

struct bt_panu {
	struct bt_panu_config config;
	BT_HANDLE accessor;
	BT_HANDLE conn;
	BT_REMOTE_DEVICE_INFO *remote_device;
	BT_TRANSACTION_ID transaction_id;
	uint8_t local_addr[6];
	GBSTMR setup_timer;
	GBSTMR rx_timer;
	GBSTMR close_timer;
	GBSTMR acl_timer;
	uint8_t rx_buf[BT_PANU_RX_BUF_SIZE];
	enum bt_panu_state state;
	bool app_installed;      /* our SDev app sits in SDEV_APPS[0x05] */
	uint16_t pool_tx_base;   /* free L2CAP send buffers when the channel opened */
	uint16_t pool_rx_base;   /* free receive buffers when the channel opened */
	uint16_t neg_tx_mtu, neg_rx_mtu; /* from L2CAP_PARAMETERS_CFM */
	unsigned int drain_polls;
	unsigned int close_polls;
	bool close_sent;
	bool acl_disconnect_requested;
	bool acl_disconnect_pending;
	bool acl_disconnect_settling;
	bool setup_accepted;
	unsigned int setup_attempts;
	bool open_pending;       /* the L2CAP open is out: no open/failed/closed event yet; the accessor
	                          * must live until it comes (bt-pan-fw) */
	/* receive path and SDev endpoint (bt_panu.c; the BT task reaches them through the session) */
	volatile uint32_t rx_head, rx_tail; /* head: stack callback, tail: our poll */
	volatile int rx_held;
	SDEV ep;
	SDEV *volatile sdev;
	volatile int ep_busy;
	SDEV_APP app[2], *saved_app[2];
	volatile uint16_t *bt_pool;
	volatile uint32_t rx_calls;  /* stack callbacks (rx_follow, rx_guard, the watchdog) */
	uint32_t rx_drained, rx_polls;
	uint32_t rx_polls_seen, rx_guard_at; /* hostlink (el71-native): rx_polls at the last guard check (dead poll timer -> restart) */
#ifdef PAN_LOG
	uint32_t dbg_tx_ok, dbg_tx_fail; /* debug log only: bt_panu_send results */
	volatile uint32_t dbg_rx_posted;  /* STM when rx_wake posted the message (0 = none) */
	struct pan_tstat dbg_send;        /* bt_panu_send (BTPAN/ENIP: one BT write) */
#endif
	volatile uint16_t rx_wake_cepid;
	volatile uint32_t rx_wake_msg;
	volatile int rx_wake_pending;
	unsigned rx_follow_idle;
	uint32_t rx_follow_calls;
	uint32_t guard_polls, guard_drained, guard_calls; /* bt_panu_rx_guard's last values */
	uint8_t rx_ring[BT_PANU_RX_RING_SIZE];
};

void bt_panu_init(struct bt_panu *panu, const struct bt_panu_config *config);
int bt_panu_start(struct bt_panu *panu);
void bt_panu_handle_bta_msg(struct bt_panu *panu, GBS_MSG *msg);
int bt_panu_send(struct bt_panu *panu, const uint8_t *data, size_t len);
void bt_panu_stop(struct bt_panu *panu);
bool bt_panu_is_stopped(const struct bt_panu *panu);
int bt_panu_deinit(struct bt_panu *panu);
/* free L2CAP send buffers now (shared pool A8DA226C) */
unsigned bt_panu_tx_free(void);
uint32_t bt_panu_rx_count(void);
#ifdef PAN_LOG
void bt_panu_dbg_line(struct bt_panu *panu, char *b, unsigned n);
#endif  /* packets the stack handed us so far */
/* BTPAN only: restart the receive poll if its timer stopped running */
void bt_panu_rx_guard(struct bt_panu *panu);
/* owner process, on config.rx_message */
void bt_panu_rx_event(struct bt_panu *panu);
void bt_panu_rx_kick(struct bt_panu *panu);

#endif
