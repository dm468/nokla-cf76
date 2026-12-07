/* bt-pan-fw flash part: main.c <-> ui.c */
#ifndef APP_H
#define APP_H
#include <stdbool.h>
#include <stdint.h>
#include "fwapi.h"

typedef struct {
	bool running;   /* a session exists (connecting, connected or disconnecting) */
	bool online;    /* the interface is registered (IP address) */
	bool link_up;   /* the L2CAP channel opened this attempt */
	uint8_t state;  /* enum bt_panu_state */
	uint32_t rx, tx;
	unsigned retry_in;  /* no session, want: seconds to the next attempt (0 = none) */
	bool bt_off;        /* ... and it waits for Bluetooth */
} APP_STATUS;

/* MMI; r = the resident block (the UI has it from its MX_ITEM/timer) */
int app_connect(struct res *r); /* -1: refused (no device, old patch, r->error 3: 0x1A00 exists = the elf
                                 * runs) or no memory (r->error 2) */
void app_disconnect(struct res *r);
void app_user_connect(struct res *r);    /* the menu: connect (refusal in r->error) */
void app_user_disconnect(struct res *r); /* the menu: disconnect / stop reconnecting */
void app_set_flags(struct res *r, unsigned flags);
void app_status(struct res *r, APP_STATUS *st);
void app_set_peer(struct res *r, const uint8_t mac[6], const char *name);

/* ui.c */
int ui_init(struct res *r);
#endif
