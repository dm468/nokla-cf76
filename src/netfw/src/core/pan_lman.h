#ifndef PAN_LMAN_H
#define PAN_LMAN_H

#include <stdbool.h>
#include <stdint.h>
#include <swilib.h>

/* pan_lman's state: in the resident block (fwapi.h), not the session: the hooks run in other
 * processes (ENIP, Java, HTTP, the WSP dispatchers) and may still be inside one when PAN goes down. */
struct pan_lman_state {
	uint32_t gateway[8];        /* ARM gateway in the ENIP handler slot (pan_lman.c) */
	uint32_t veneer[3][2];      /* ARM "ldr pc,[pc,#-4]; .word f" for gateway words 3/4/6: the hooks
	                             * VKP's dispatchers call only RAM addresses (A8000000..ADFFFFFC) */
	volatile bool ready;        /* interface up: serve NAP requests */
	uint8_t bearer;
	uint16_t iface;
	unsigned pin;               /* our process's socket registration index (NREG = none) */
	unsigned elf_pin;           /* ElfLoader helper's (NREG = none / no ElfLoader) */
	unsigned owned;             /* bit per context we created */
	int self_cid;               /* the context of elfs' sockets, or -1 */
	volatile uint32_t *pdp_dns;
	uint32_t pdp_saved[3];
	GBSTMR poll_timer;
	void *java_proc, *http_proc, *enip_proc;
	GBS_PROC_CALLBACK java_old, http_old, enip_old;
	REGSOCKCEPID_DATA reg;      /* RegisterCepidForSocketWork's argument (kept: the firmware may keep it) */
};

/*
 * Make phone applications (Java, HTTP_DOWNLOAD, WSP browser, elfs) use the PAN interface.
 * See pan_lman.c for the mechanism.
 */

/* MMI, once at boot: initialise the state (no firmware registration). */
void pan_lman_init(void);
/* MMI, on Connect, our process exists: register it for sockets. */
void pan_lman_attach(void);
/* BTPAN, the session is down: release the socket registration; 1 = nothing refers to our cepid. */
int pan_lman_detach(void);
/* PAN interface registered in ENIP as (driver bearer, iface): start serving NAP requests. */
__attribute__((long_call)) void pan_lman_up(uint8_t bearer, uint16_t iface, uint32_t local_ip, uint32_t dns1, uint32_t dns2);
/* Before the ENIP driver goes away: stop serving, restore hooks, release our contexts. */
__attribute__((long_call)) void pan_lman_down(void);
/* Periodic (~1 s): install hooks for processes that appear later. */
void pan_lman_poll(void);

/* The hooks VKP in flash (patches/): our gateway serves its three hooks. An older version has
 * only the first two (no WSP availability hook); connecting is refused then. */
enum { PATCH_OK, PATCH_NONE, PATCH_OLD };
int hooks_patch_state(void);

#endif
