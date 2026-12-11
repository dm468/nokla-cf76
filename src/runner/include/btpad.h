/* btpad.h — Bluetooth LE gamepad (Xbox Wireless Controller, HOGP) owned by the runner beside EL71's own Bluetooth.
 *
 * The EL71 stack drives the Nokia's Pronto controller through the H4 bridge (dev/btuart.c, EL71_BT=smd).  EL71 is
 * classic BR/EDR only (it never sends an LE command), so the runner multiplexes the same controller: it opens its
 * own LE link to the gamepad that KaiOS bonded, encrypts it with the LTK from KaiOS's bt_config.conf (read only),
 * does the GATT/HID client itself and hides everything about that link from EL71 (its LE events, its connection
 * handle in events / ACL / Number Of Completed Packets, its own commands' Command Complete / Status).
 * Reports -> EL71 keys (input.h key_event) + analog state for ELFs (rsvc 0x600, rsvc_proto.h).
 *
 * Code: btpad_hid.c (Report Map parser, report decoding, button -> key mapping; pure, unit-tested) and
 * dev/btpad.c (HCI multiplexer, LE link, ATT/GATT client, config; transport given by the owner: btuart.c).
 * Pairing: the runner pairs the pad itself (LE Secure Connections "Just Works", btpad_smp.c crypto) and keeps its own
 * bond in $EL71N_DIR/pad.bond (0600; KaiOS's config is never touched).  Trigger: `el71.sh pad-pair` = the file
 * $EL71N_DIR/PAD_PAIR (seconds, polled every 2 s while EL71 runs, or used at the next start), or EL71_PAD_PAIR=SECS.
 * The pad must be in pairing mode (Xbox: hold the pair button until the logo blinks fast).  The bond is made with
 * EL71's own Bluetooth address (the controller's public address); the pad later reconnects with directed adverts to
 * it (resolving list + filter accept list + background LE Create Connection).
 * Env:
 *   EL71_PAD=0       off.  Default: armed; reconnects when pad.bond exists, otherwise idle until a pairing request.
 *   EL71_PAD_BOND    bond file (default $EL71N_DIR/pad.bond);  EL71_PAD_PAIRFILE (default $EL71N_DIR/PAD_PAIR)
 *   EL71_PAD_PAIR=S  look for a pad in pairing mode for S seconds right at start
 *   EL71_PAD_CONF    a KaiOS bt_config.conf to take the bond from instead (experiment: did not reconnect)
 *   EL71_PAD_ADDR    xx:xx:xx:xx:xx:xx: which device of EL71_PAD_CONF
 *   EL71_PAD_MAP     "A=OK,B=RSOFT,X=5,LT=none,..." overrides of the button -> EL71 key map (names: input.c
 *                    key_from_name, "none" = unmapped); also read from the file EL71_PAD_MAPFILE (default
 *                    $EL71N_DIR/pad.map: same NAME=KEY items, one per line or comma separated, '#' comments)
 *   EL71_PAD_STICK=0 left stick does not act as the d-pad
 *   EL71_PAD_RL=0    no resolving list / filter accept list for the reconnection
 *   EL71_PAD_LOG=1   log every report / ATT / SMP packet */
#pragma once
#include <stdint.h>
#include <stdbool.h>

/* ---------------- logical buttons (bit numbers; also the rsvc_pad_t.buttons bits, rsvc_proto.h) ---------------- */
enum {
    PADB_A, PADB_B, PADB_X, PADB_Y, PADB_LB, PADB_RB, PADB_VIEW, PADB_MENU, PADB_XBOX, PADB_LS, PADB_RS, PADB_SHARE,
    PADB_UP, PADB_DOWN, PADB_LEFT, PADB_RIGHT,       /* d-pad (hat) */
    PADB_LT, PADB_RT,                                /* triggers past the digital threshold */
    PADB_SUP, PADB_SDOWN, PADB_SLEFT, PADB_SRIGHT,   /* left stick as directions (with hysteresis) */
    PADB_COUNT
};

typedef struct {
    uint32_t buttons;          /* PADB_* bits */
    int16_t lx, ly, rx, ry;    /* -32768..32767, centre 0, y down = positive (HID) */
    uint16_t lt, rt;           /* 0..1023 */
    uint8_t hat;               /* 0 centre, 1 up, 2 up-right ... 8 up-left */
} pad_state_t;

/* user activity (keeps the backlight on, fb_user_activity): a button changed or is held, a stick or trigger moved
 * noticeably or is held off-centre */
bool padh_activity(const pad_state_t *prev, const pad_state_t *cur);

/* ---------------- HID Report Map (btpad_hid.c) ---------------- */
#define PADH_MAXF 48
typedef struct {
    uint8_t report_id;         /* 0 = reports without ID */
    uint16_t page, usage;
    uint16_t bit, size;        /* offset in the report (after the ID byte, if any), width in bits */
    int32_t lmin, lmax;
    bool is_signed;
} padh_field_t;

typedef struct {
    padh_field_t f[PADH_MAXF];
    unsigned n;
    bool ids;                  /* the map uses report IDs */
} padh_map_t;

int  padh_parse(const uint8_t *d, unsigned n, padh_map_t *m);    /* input fields only; returns field count */
/* decode one input report (data without the ID byte) of report_id into *s; known = true if this report carried
 * any gamepad field.  m == NULL or no field for that ID -> fixed Xbox BLE layout (16 bytes, report 1). */
bool padh_decode(const padh_map_t *m, uint8_t report_id, const uint8_t *d, unsigned n, pad_state_t *s);
/* d-pad, trigger and stick derived bits (hysteresis uses the previous buttons) */
void padh_derive(pad_state_t *s, uint32_t prev_buttons);

/* button -> EL71 key map */
typedef struct { int key[PADB_COUNT]; } padh_keymap_t;
void padh_keymap_default(padh_keymap_t *k);
int  padh_keymap_apply(padh_keymap_t *k, const char *spec);       /* "A=OK,B=RSOFT"; returns entries applied / -1 */
const char *padh_button_name(int b);
/* EL71 keys that must be down for these buttons: writes up to max codes, returns the count */
unsigned padh_keys_for(const padh_keymap_t *k, uint32_t buttons, int *keys, unsigned max);

/* ---------------- HCI multiplexer (dev/btpad.c) ---------------- */
typedef struct {
    void (*cmd)(const uint8_t *c, unsigned n);       /* HCI command: opcode LE16, len, params */
    void (*acl)(const uint8_t *a, unsigned n);       /* ACL: handle|flags LE16, len LE16, data */
} btpad_io_t;

int  btpad_init(const btpad_io_t *io);                /* config, keys; 1 = enabled */
bool btpad_enabled(void);
void btpad_start(void);                               /* controller was just reset by the owner (setup now) */
/* controller -> host event (code, len, params).  Returns 1 = ours, do not pass it on.  May rewrite *n / e
 * (Number Of Completed Packets without our handle). */
int  btpad_on_event(uint8_t *e, unsigned *n);
int  btpad_on_acl(const uint8_t *a, unsigned n);      /* 1 = our connection handle */
void btpad_on_guest_cmd(uint8_t *c, unsigned n);      /* EL71's command before it goes out (may patch it) */
void btpad_on_owner_cmd(const uint8_t *c, unsigned n);/* the owner's own commands (bridge Reset...): bookkeeping */
void btpad_tick(uint64_t now_ns);                     /* >= every 100 ms: timeouts, retries */
void btpad_fini(void);

/* state for rsvc (any thread) */
enum { PAD_ST_OFF, PAD_ST_SEARCH, PAD_ST_SETUP, PAD_ST_READY };
typedef struct {
    int state;
    uint32_t seq;              /* reports received */
    pad_state_t s;
    int battery;               /* % or -1 */
    uint64_t last_ns;          /* CLOCK_MONOTONIC of the last report (0 none) */
    uint32_t age_ms;           /* since the last report (0xFFFFFFFF none) */
    bool keys;                 /* EL71 keys from the pad on */
    unsigned pair_left_s;      /* seconds left of a pairing search (0 none) */
    bool bonded;               /* a pad is paired (bond loaded) */
} btpad_snapshot_t;
void btpad_snapshot(btpad_snapshot_t *o);
/* rsvc: an ELF reads the pad raw -> no EL71 keys meanwhile; off lasts while touch() comes at least every 3 s */
void btpad_keys_enable(bool on);
void btpad_keys_touch(void);
/* rsvc 0x701 (overlay open): EL71 keys from the pad on regardless of btpad_keys_enable(false) */
void btpad_keys_force(bool on);
/* rsvc 0x70C (the overlay's "Pair gamepad", any thread; done at the next btpad_tick, like the PAD_PAIR file):
 * secs > 0 = look for a pad in pairing mode for secs (10..600) s, 0 = stop looking.  0 / -1 not enabled */
int  btpad_pair_request(unsigned secs);
/* forget the paired pad: pad.bond deleted, the link dropped, idle until the next pairing.  0 / -1 not enabled */
int  btpad_forget(void);

/* exposed for tests */
void btpad_aes128(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]);   /* FIPS-197, MSB-first bytes */
void btpad_rpa(const uint8_t irk_lsb[16], const uint8_t prand[3], uint8_t addr_lsb[6]);
int  btpad_load_config(const char *path, const char *want_addr, int any_hid);       /* 1 found */
/* LE Secure Connections crypto (btpad_smp.c), MSB-first values as in the Core spec */
void btpad_cmac(const uint8_t key[16], const uint8_t *m, unsigned n, uint8_t out[16]);
void btpad_f4(const uint8_t u[32], const uint8_t v[32], const uint8_t x[16], uint8_t z, uint8_t out[16]);
void btpad_f5(const uint8_t w[32], const uint8_t n1[16], const uint8_t n2[16], const uint8_t a1[7], const uint8_t a2[7],
              uint8_t mackey[16], uint8_t ltk[16]);
void btpad_f6(const uint8_t w[16], const uint8_t n1[16], const uint8_t n2[16], const uint8_t r[16], const uint8_t io[3],
              const uint8_t a1[7], const uint8_t a2[7], uint8_t out[16]);
int  btpad_p256_pub(const uint8_t priv[32], uint8_t pub[64]);
int  btpad_p256_dh(const uint8_t priv[32], const uint8_t peer[64], uint8_t dh[32]);
int  btpad_bond_load(const char *path);               /* 1 = a bond was read */
int  btpad_bond_save(const char *path);               /* the current bond; 0 ok */
void btpad_test_reset(void);
uint16_t btpad_test_handle(void);
