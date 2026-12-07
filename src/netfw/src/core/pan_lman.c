/*
 * Phone applications over the PAN interface, through the native LMAN.
 *
 * An application does not just open sockets: it first asks LMAN to connect its NAP profile.
 * With a GPRS profile LMAN would activate a PDP context (no SIM -> "Network not available").
 * But FUN_a0974ac4 REUSES an existing context instead, without touching SM/GMM, when one has
 * bearer 1, the same profile name, state 4, and the request's profile has +0x1A8 != 0
 * (ghidra-el71/lman-connect-path.txt). It then answers the application "connected".
 *
 * A socket takes its interface from that context: socket() reads bearer (+1) and the interface
 * number (+4, written by attach_IF) of the owner's context, and ENIP picks the IP driver whose
 * (iface_bearer_id, iface_index) is exactly that pair (A0A65862). So we prepare such a context,
 * attach OUR interface number to it, and register our ENIP driver with bearer 1: the
 * application's sockets then go through the PAN driver with no socket interception.
 *
 * Where the NAP request is caught:
 *   - Java (service 3) msg 6245/6246 and HTTP_DOWNLOAD (4338) msg 6240: process handler hook;
 *   - WSP browser and elfs (RequestLMANConnect called directly): the flash dispatchers of the
 *     hooks VKP (patches/). They find our callbacks through a gateway that sits in
 *     the ENIP process handler (proc+0x3C) and forwards normal ENIP calls unchanged.
 * Contexts are pinned to the elf helper's socket registration, so a client's disconnect never
 * reaches SM/PDP; they are released (DISCONNECT_IND to the other owners) when PAN goes down.
 */
#include "fwapi.h"
#include "pan_lman.h"
#include "bt_pan_netif.h"

#include <swilib.h>

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "enip.h"

void bt_pan_rx_guard(void); /* main.c: the session image's, if a session exists */

#define PAN_ENIP_CEPID 0x40B4
#define PAN_HTTP_CEPID 0x4338
#define PAN_HANDLER(p) (*(GBS_PROC_CALLBACK *)((char *)(p) + 0x3C))
#define PAN_RAM(p) ((uint32_t)(p) >= 0xA8000000u && (uint32_t)(p) < 0xAE000000u - 64u)
#define PAN_FLASH(p) ((uint32_t)(p) >= 0xA0000000u && (uint32_t)(p) < 0xA2000000u)
#define CTX ((volatile unsigned char *)RamLmanContexts())
#define REFS ((volatile uint32_t *)RamLmanRefs())
#define NREG 14u

/* state: struct pan_lman_state in the resident block (no static RAM: the code runs from flash) */
#define LM (&res_find()->lm) /* any process: the hooks run in ENIP/Java/HTTP/WSP too */
#define pan_ready (LM->ready)
#define pan_bearer (LM->bearer)
#define pan_iface (LM->iface)
#define pin (LM->pin)
#define owned (LM->owned)
#define self_cid (LM->self_cid)
#define pdp_dns (LM->pdp_dns)
#define pdp_saved (LM->pdp_saved)
#define poll_timer (LM->poll_timer)
#define java_proc (LM->java_proc)
#define http_proc (LM->http_proc)
#define enip_proc (LM->enip_proc)
#define java_old (LM->java_old)
#define http_old (LM->http_old)
#define enip_old (LM->enip_old)
#define elf_pin (LM->elf_pin)
#define pan_gateway (LM->gateway)
static void self_release(void);
/*
 * The resolver (FUN_a0978a34) takes DNS servers for a bearer-1 owner not from our driver but
 * from the GPRS PDP driver table A8E9E9CC[iface] (ENIP_IP_DRIVER, 0x2C each): +4 local ip,
 * +8 dns1, +C dns2; both DNS empty -> error 206B. Filled while PAN is up, restored after.
 */
#define PDP_DRIVERS LIB_ENTRY(0x8471) /* RamPdpDrivers */
#define PDP_DRIVER_COUNT 8u


static void helper_init(void) {
	unsigned cepid = GBS_GetCurCepid();

	if (GetSocketRegIndex(cepid) >= NREG)
		RegisterCepidForSocketWork(&LM->reg);
	pin = GetSocketRegIndex(cepid);
}

/*
 * bt-pan-fw: helper_init runs in our own process (fwglue SUBPROC), so `pin` is BTPAN's registration,
 * not ElfLoader's helper. Elfs open sockets and resolve names from the helper (440A): register it too
 * and give it a ref on the self context, as the elf's helper registration had. Firmware's
 * find-or-take (FUN_a09769f4 = library LMAN_GetRegSlot, asserts when the table is full: checked first)
 * and fill (FUN_a09773f6 = LMAN_FillReg), as RegisterCepidForSocketWork does for the caller.
 */
#define ELF_HELPER_CEPID 0x440Au
#define REG_SLOT ((unsigned (*)(unsigned))FW_REG_SLOT) /* fw/<FW>.h */
#define REG_FILL ((int (*)(unsigned, const REGSOCKCEPID_DATA *, int))FW_REG_FILL)
#define FW_REG_CEPID(r) (*(volatile uint16_t *)((volatile unsigned char *)RamSocketRegs() + (r) * 0x14u))

static void elf_helper_reg(void) {
	static const REGSOCKCEPID_DATA reg = {0x80, 0xffff, 0};
	unsigned r;

	if (!GetGBSProcAddress(ELF_HELPER_CEPID)) {
		elf_pin = NREG; /* no ElfLoader: no elfs */
		return;
	}
	LockSched();
	r = GetSocketRegIndex(ELF_HELPER_CEPID);
	if (r >= NREG) {
		for (r = 0; r < NREG && FW_REG_CEPID(r) != 0xffffu; ++r)
			;
		if (r < NREG && (r = REG_SLOT(ELF_HELPER_CEPID)) < NREG)
			REG_FILL(r, &reg, 1);
	}
	elf_pin = r;
	UnlockSched();
}


/* A NAP container was selected: make LMAN reuse a context on our interface. -> cid or -1 */
static int pan_prepare(uint32_t container) {
	unsigned char *p;
	unsigned n, cid, i;
	_Alignas(uint32_t) CTX_NAPDEF profile;
	uint32_t shareable = 1;

	if (!pan_ready || pin >= NREG || !PAN_RAM(container))
		return -1;
	p = (unsigned char *)(uintptr_t)*(uint32_t *)(uintptr_t)(container + 4);
	if (!PAN_RAM(p))
		return -1;
	for (n = 0; n < 25 && p[n]; ++n)
		;
	/* Same GPRS branch as RequestLMANConnect. Never convert CSD. */
	if (!(p[0x34] == 3 || (!p[0x34] && p[0xa0] == 5)))
		return -1;
	if (!p[0x30])
		return -1;
	if (!n || n == 25)
		return -1;
	for (i = 0; i < 8; ++i) {
		if (CTX[i * 0x70 + 1] != 0xff && !strcmp((const char *)(CTX + i * 0x70 + 8), (char *)p)) {
			/* never hand out somebody else's or a non-UP context as ours */
			if ((owned & (1u << i)) && CTX[i * 0x70] == 4 && CTX[i * 0x70 + 1] == 1)
				return (int)i;
			return -1;
		}
	}
	/* Apps must get the lowest free cid: with the browser on cid 2 (cid 1 held by our
	 * context) RAP_BEARER corrupted memory and died (data abort in async_gethostbyname).
	 * Ours normally sits on cid >= 2 (pan_self_context); give way if it ever got cid 1. */
	if (self_cid >= 0 && self_cid < 2)
		self_release();
	for (i = 0; i < 8; ++i)
		if (CTX[i * 0x70 + 1] == 0xff)
			break;
	if (i == 8)
		return -1; /* the allocator asserts on a full table */
	cid = LMAN_AllocContext(1, 1);
	if (cid >= 8)
		return -1;
	/* only the bounded profile name, not GPRS addresses/credentials */
	memset(&profile, 0, sizeof(profile));
	memcpy(profile.body, p, n);
	memcpy(profile.body + 0x1a8, &shareable, sizeof(shareable));
	LMAN_SetProfile(cid, &profile);
	/* our interface before the state change: SetState notifies, sockets may follow at once */
	lman_connection_attach_IF((uint16_t)cid, pan_iface, 0xffffu);
	LMAN_SetRef(pin, cid, 1);
	LMAN_SetState(cid, 4);
	owned |= 1u << cid;
	return (int)cid;
}

/* Context for ElfLoader's helper process (0x440A): sockets of every elf take the context their cepid holds a ref on. Kept off cid 1, which the
 * browser must get: take the two lowest free slots and free the lower one. Name matches no
 * NAP profile, so apps never reuse it. */
static void pan_self_context(void) {
	_Alignas(uint32_t) CTX_NAPDEF profile;
	static const char name[] = "HOSTNET"; /* el71-native: no BT naming */
	unsigned cid, i, spare, free_slots = 0;

	for (i = 0; i < 8; ++i)
		if (CTX[i * 0x70 + 1] == 0xff)
			++free_slots;
	if (free_slots < 2)
		return; /* the allocator asserts on a full table; leave one for apps */
	cid = LMAN_AllocContext(1, 1);
	if (cid >= 8)
		return;
	if (cid < 2) {
		spare = cid;
		cid = LMAN_AllocContext(1, 1);
		LMAN_FreeContext(spare);
		if (cid >= 8)
			return;
	}
	memset(&profile, 0, sizeof(profile));
	memcpy(profile.body, name, sizeof(name));
	LMAN_SetProfile(cid, &profile);
	lman_connection_attach_IF((uint16_t)cid, pan_iface, 0xffffu);
	LMAN_SetRef(pin, cid, 1);
	if (elf_pin < NREG && elf_pin != pin)
		LMAN_SetRef(elf_pin, cid, 1);
	LMAN_SetState(cid, 4);
	owned |= 1u << cid;
	self_cid = (int)cid;
}

static void self_release(void) {
	unsigned cid = (unsigned)self_cid, r;

	if (self_cid < 0)
		return;
	LockSched();
	for (r = 0; r < NREG; ++r)
		REFS[r * 8 + cid] = 0;
	LMAN_FreeContext(cid);
	owned &= ~(1u << cid);
	self_cid = -1;
	UnlockSched();
}

/* first frame of a process queue that is a real message (A009121C walk) */
static uint32_t *pan_frame(void *proc) {
	uint32_t *f = (uint32_t *)(uintptr_t)*(uint32_t *)((char *)proc + 0x24);

	while (f) {
		unsigned flags = f[2];
		if (!(flags & 0x80) && (flags & 0x7f) != 0x42 && (flags & 0x7f) != 3)
			break;
		f = (uint32_t *)(uintptr_t)f[0];
	}
	return f;
}

static uint32_t *pan_payload(uint32_t *f) {
	uint32_t *payload = f + 6;

	/* short type 41 refers to an external long frame */
	if (*(uint16_t *)((char *)f + 0x14) < 13 && (f[2] & 0x7f) == 0x41)
		payload = PAN_RAM(f[6]) ? (uint32_t *)(uintptr_t)(f[6] + 0x18) : NULL;
	return payload;
}

/* Message numbers the NAP selector (EL71 A07053A8) is created with: Java selection / Java's message
 * to its own service with the context / HTTP_DOWNLOAD selection. EL71 and E71 sw45: 6245 / 6246 / 6240
 * (EL71 A0A07BF4, A0A07D4C, A0ACB0F2). S75 sw52: 6240 / 6241 / 623B (fw/S75v52.h; selector A033BD3A, event
 * layout, context +0x90 and LMAN +1A8 identical, bt-pan/S75-PORT.txt). */
#ifdef FW_JAVA_MSG
#define pan_msg(m) ((m) == 0x6245 ? FW_JAVA_MSG : (m) == 0x6246 ? FW_JAVA_CTX_MSG : FW_HTTP_MSG)
#else
#define pan_msg(m) (m)
#endif

/* Java: 6245 (NAP selected) / 6246; its handler sets the profile's +1A8 itself. */
static void java_hook(void) {
	uint32_t *f = pan_frame(java_proc);

	if (f) {
		unsigned msg = *(uint16_t *)((char *)f + 0x10);
		uint32_t *payload = pan_payload(f);

		if (payload && msg == pan_msg(0x6245) && PAN_RAM(payload[0])) {
			unsigned char *event = (unsigned char *)(uintptr_t)payload[0];
			if (!event[0x14])
				pan_prepare(*(uint32_t *)(event + 0x18));
		} else if (payload && msg == pan_msg(0x6246) && PAN_RAM(payload[1])) {
			unsigned char *ctx = (unsigned char *)(uintptr_t)payload[1];
			pan_prepare(*(uint32_t *)(ctx + 0x90));
		}
	}
	java_old();
}

/* HTTP_DOWNLOAD: 6240 (NAP selector created) connects inside the original handler, so the
 * context must be ready before it runs. Mark the transient NAP copy shareable (+1A8). */
static void http_hook(void) {
	uint32_t *f = pan_frame(http_proc);

	if (f && *(uint16_t *)((char *)f + 0x10) == pan_msg(0x6240)) {
		uint32_t *payload = pan_payload(f);

		if (payload && PAN_RAM(payload[0])) {
			unsigned char *event = (unsigned char *)(uintptr_t)payload[0];
			uint32_t container = *(uint32_t *)(event + 0x18);

			if (!event[0x14] && PAN_RAM(container)) {
				unsigned char *p = (unsigned char *)(uintptr_t)*(uint32_t *)(uintptr_t)(container + 4);
				if (PAN_RAM(p) && pan_prepare(container) >= 0)
					*(uint32_t *)(p + 0x1a8) = 1;
			}
		}
	}
	http_old();
}

/* LMAN flash dispatcher: RequestLMANConnect entry, in the caller's process (WSP, elfs). */
static void before_connect(void *request) {
	unsigned char *r = request;
	uint32_t container;
	unsigned char *p;

	PLOG("before_connect %X ready %d type %u r9 %u", (unsigned)request, pan_ready, PAN_RAM(request) ? r[0] : 99, PAN_RAM(request) ? r[9] : 99);
	if (!PAN_RAM(request) || !pan_ready)
		return;
	if (r[0] || r[9] != 4)
		return; /* type 0, NAP-container variant */
	container = *(uint32_t *)(r + 0x0c);
	if (!PAN_RAM(container))
		return;
	p = (unsigned char *)(uintptr_t)*(uint32_t *)(uintptr_t)(container + 4);
	if (!PAN_RAM(p))
		return;
	{
		int c = pan_prepare(container);
		PLOG("before_connect: profile \"%.24s\" -> cid %d", (char *)p, c);
		if (c >= 0)
			*(uint32_t *)(p + 0x1a8) = 1;
	}
}

/* WSP online dispatcher: instead of the cellular offline policy while PAN is up. */
static int wsp_online(void) {
	PLOG("wsp_online: ready %d pin %u", pan_ready, pin);
	return pan_ready && pin < NREG;
}

/* WSP availability dispatcher: advertise configured GPRS NAPs as available while PAN is up. */
static int wsp_bearer(int bearer, int nap) {
	const unsigned char *prefs;
	char key[48], type[12];
	unsigned length = sizeof(type) - 1;
	unsigned native;

	PLOG("wsp_bearer? %d nap %d ready %d pin %u", bearer, nap, pan_ready, pin);
	if (!pan_ready || pin >= NREG || bearer < 0 || nap < 0 || nap >= 20)
		return -1;
	prefs = WSP_GetObject(0x17);
	if (!PAN_RAM(prefs) || bearer != *(const int16_t *)(prefs + 0x30))
		return -1;
	memset(type, 0, sizeof(type));
	snprintf(key, sizeof(key), "browser:napdef..%d.bearer..0", nap);
	if (!WSP_ReadProperty(key, type, &length))
		return -1;
	type[sizeof(type) - 1] = 0;
	if (strcmp(type, "GSM-GPRS"))
		return -1;
	native = WSP_GetConnectionState(bearer, nap);
	PLOG("wsp_bearer %d nap %d type %s native %u", bearer, nap, type, native);
	/* the native enum: connectable until LMAN's CNF makes the WSP state 2 */
	return native == 2 ? 3 : 2;
}

/*
 * Executable ARM gateway in the ENIP process handler slot, also the discovery record of the
 * flash dispatchers of the hooks VKP (fixed layout: BTN1/BTN2/BTN3 magics).
 * Word0 ARM "LDR pc,[pc,#0]" forwards every normal ENIP call to word2 = the original handler.
 * Words 3/4/6 are called only by the dispatchers after checking opcode/magic/RAM bounds.
 */

static void hooks_install(void) {
	void *p;
	unsigned cepid;

	LockSched();
	if (!enip_proc) {
		p = GetGBSProcAddress(PAN_ENIP_CEPID);
		if (p && *(uint16_t *)((char *)p + 12) == PAN_ENIP_CEPID && PAN_FLASH(PAN_HANDLER(p))) {
			enip_proc = p;
			enip_old = PAN_HANDLER(p);
			pan_gateway[2] = (uint32_t)enip_old; /* LDR pc interworks (ARMv5) */
			pan_gateway[3] = (uint32_t)LM->veneer[0]; /* before_connect */
			pan_gateway[4] = (uint32_t)LM->veneer[1]; /* wsp_online */
			pan_gateway[6] = (uint32_t)LM->veneer[2]; /* wsp_bearer */
			PAN_HANDLER(p) = (GBS_PROC_CALLBACK)(void *)pan_gateway;
		}
	}
	if (!java_proc) {
		cepid = GetServiceCepid(3) & 0xffffu;
		p = cepid ? GetGBSProcAddress(cepid) : NULL;
		if (p && *(uint16_t *)((char *)p + 12) == cepid && PAN_FLASH(PAN_HANDLER(p))) {
			java_proc = p;
			java_old = PAN_HANDLER(p);
			PAN_HANDLER(p) = java_hook;
		}
	}
	if (!http_proc) {
		p = GetGBSProcAddress(PAN_HTTP_CEPID);
		if (p && *(uint16_t *)((char *)p + 12) == PAN_HTTP_CEPID && PAN_FLASH(PAN_HANDLER(p))) {
			http_proc = p;
			http_old = PAN_HANDLER(p);
			PAN_HANDLER(p) = http_hook;
		}
	}
	UnlockSched();
}

static void hooks_restore(void) {
	LockSched();
	if (enip_proc && GetGBSProcAddress(PAN_ENIP_CEPID) == enip_proc &&
		PAN_HANDLER(enip_proc) == (GBS_PROC_CALLBACK)(void *)pan_gateway)
		PAN_HANDLER(enip_proc) = enip_old;
	if (java_proc && PAN_HANDLER(java_proc) == java_hook)
		PAN_HANDLER(java_proc) = java_old;
	if (http_proc && GetGBSProcAddress(PAN_HTTP_CEPID) == http_proc &&
		PAN_HANDLER(http_proc) == http_hook)
		PAN_HANDLER(http_proc) = http_old;
	enip_proc = java_proc = http_proc = NULL;
	UnlockSched();
}

static void contexts_release(void) {
	unsigned cid, r;

	LockSched();
	for (cid = 0; cid < 8; ++cid) {
		if (!(owned & (1u << cid)))
			continue;
		for (r = 0; r < NREG; ++r) {
			if (!REFS[r * 8 + cid])
				continue;
			if (r != pin && r != elf_pin) {
				volatile uint16_t *reg = (volatile uint16_t *)((unsigned char *)RamSocketRegs() + r * 0x14);
				GBS_SendMessage(reg[0], reg[1] + LMAN_DISCONNECT_IND - LMAN_CONNECT_CNF, 0,
								(void *)cid, 0);
			}
			REFS[r * 8 + cid] = 0;
		}
		/* not SetState(0): it queries a physical PDP that does not exist */
		LMAN_FreeContext(cid);
	}
	owned = 0;
	UnlockSched();
}

/* The hooks VKP puts its three dispatchers at the same flash addresses on EL71 and E71 sw45
 * (the hook sites jump there). Each starts with STMFD SP!,{R0-R6,LR}; LDR R0,[PC,#n]. */
static int dispatcher_present(uint32_t address, uint32_t ldr) {
	const volatile uint32_t *p = (const volatile uint32_t *)address;

	return p[0] == 0xE92D407Fu && p[1] == ldr;
}

int hooks_patch_state(void) {
	int lman = dispatcher_present(0xA15BFC00u, 0xE59F0098u);
	int online = dispatcher_present(0xA15BFE00u, 0xE59F00B4u);
	int avail = dispatcher_present(0xA15BF800u, 0xE59F00DCu); /* missing in the old VKP */

	if (lman && online && avail)
		return PATCH_OK;
	if (!lman && !online && !avail)
		return PATCH_NONE;
	return PATCH_OLD;
}

void pan_lman_up(uint8_t bearer, uint16_t iface, uint32_t local_ip, uint32_t dns1, uint32_t dns2) {
	pan_bearer = bearer;
	pan_iface = iface;
	if (bearer == 1 && iface < PDP_DRIVER_COUNT && !pdp_dns) {
		volatile uint32_t *d = (volatile uint32_t *)(PDP_DRIVERS + iface * 0x2cu);

		LockSched();
		pdp_saved[0] = d[1];
		pdp_saved[1] = d[2];
		pdp_saved[2] = d[3];
		d[1] = local_ip;
		d[2] = dns1;
		d[3] = dns2 ? dns2 : dns1;
		pdp_dns = d;
		UnlockSched();
	}
	PLOG("lman up: bearer %u iface %u pin %u", bearer, iface, pin);
	if (pin >= NREG)
		return;
	hooks_install();
	pan_ready = true;
	elf_helper_reg();
	pan_self_context(); /* elfs' sockets (helper 440A) */
	GBS_StartTimerProc(&poll_timer, 216, (void (*)(GBSTMR *))pan_lman_poll);
}

void pan_lman_down(void) {
	if (!pan_ready && !enip_proc && !java_proc && !http_proc && !owned && !pdp_dns)
		return;
	pan_ready = false;
	if (pdp_dns) {
		LockSched();
		pdp_dns[1] = pdp_saved[0];
		pdp_dns[2] = pdp_saved[1];
		pdp_dns[3] = pdp_saved[2];
		pdp_dns = NULL;
		UnlockSched();
	}
	if (IsTimerProc(&poll_timer))
		GBS_StopTimer(&poll_timer);
	hooks_restore();
	contexts_release();
	self_cid = -1;
}

void pan_lman_poll(void) {
	PAN_HB(HB_T_LMAN);
	if (!pan_ready)
		return;
	GBS_StartTimerProc(&poll_timer, 216, (void (*)(GBSTMR *))pan_lman_poll);
	bt_pan_rx_guard(); /* main.c */
	if (!java_proc || !http_proc)
		hooks_install(); /* Java/HTTP processes may start after PAN came up */
}

void pan_lman_init(void) {
	static const uint32_t gateway[8] = {0xE59FF000u, 0x314E5442u, 0, 0, 0, 0x324E5442u, 0, 0x334E5442u};
	static const REGSOCKCEPID_DATA reg = {0x80, 0xffff, 0};

	memcpy(LM->gateway, gateway, sizeof(gateway)); /* the caller syncs the caches */
	LM->veneer[0][0] = LM->veneer[1][0] = LM->veneer[2][0] = 0xE51FF004u; /* ldr pc,[pc,#-4] */
	LM->veneer[0][1] = (uint32_t)before_connect;
	LM->veneer[1][1] = (uint32_t)wsp_online;
	LM->veneer[2][1] = (uint32_t)wsp_bearer;
	LM->reg = reg;
	pin = elf_pin = NREG;
	self_cid = -1;
}

/* MMI, on Connect, once our process exists: register it for sockets (in the process: the firmware
 * registers the current cepid). Queued before the session's MSG_INIT, so done before pan_lman_up. */
void pan_lman_attach(void) {
	if (!PAN_RAM(RamSocketRegs()) || !PAN_RAM(RamLmanContexts()) || !PAN_RAM(RamLmanRefs()))
		return;
	SUBPROC((void *)helper_init);
}

/* BTPAN, after pan_lman_down, before the process is killed: release our socket registration.
 * FUN_a0976b1a (the firmware's release by cepid) checks for refs over 14 entries of an 8-entry row,
 * i.e. also the next registration's first 6: it can refuse because of another process. So check
 * our own row here (contexts_release cleared it) and reset the slot as it does (FUN_a097691c).
 * 0: something still refers to our cepid: keep the process. */
int pan_lman_detach(void) {
	unsigned cepid = GBS_GetCurCepid(), r, cid;

	if (pan_ready || owned)
		return 0;
	LockSched();
	if ((r = GetSocketRegIndex(cepid)) < NREG) {
		for (cid = 0; cid < 8 && !REFS[r * 8 + cid]; ++cid)
			;
		if (cid == 8)
			((void (*)(unsigned))FW_REG_RESET)(r);
	}
	pin = NREG;
	UnlockSched();
	return GetSocketRegIndex(cepid) >= NREG;
}
