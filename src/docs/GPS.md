# GPS for EL71 ELFs (runner services 0x800)

The el71-native runner gives ELFs the Nokia 2780's own GNSS receiver (GPS + GLONASS + others, the Qualcomm
modem's engine) through the runner services entry `RSVC_SWI` (swilib 0x3F9), op group 0x800.  Protocol header:
`runner/include/rsvc_proto.h` (keep an identical copy in the ELF).  Runner side: `runner/src/dev/gps.c`.
Demo ELF: `builds/gpsview` (`gpsview_ELKA.elf`).

## How the runner gets fixes

QMI LOC service (0x10) of the modem over the MSM IPC router (`AF_MSM_IPC`, the transport `gsm/modem.c` uses for
calls/SMS).  The runner opens its own socket = one more LOC client next to KaiOS's GPS HAL
(`android.hardware.gnss@2.0-service-qti`, `loc_launcher`, which keep running untouched in EL71 mode).  Each LOC
client has its own fix session, so KaiOS's location state is not changed.  Messages: REG_EVENTS 0x21 (position
report, SV info, engine state, fix session state), START 0x22 (periodic, high accuracy, intermediate reports,
1000 ms; `EL71_GPS_INTERVAL_MS`), STOP 0x23; indications 0x24 position report, 0x25 GNSS SV info.
Rejected: the GNSS HAL (HIDL binder from a static binary; it is KaiOS's), NMEA device nodes (none on this phone).

Cost when unused: none (no socket, no thread before the first `GPS_OPEN`).  With a session: thread `gps` sleeps in
`poll()`; ~2 wake-ups/s from the engine's reports.

## Power

An open session does **not** keep the phone awake.  Whenever the runner's power manager (`dev/pm.c`) lets the
phone sleep (EL71 idle: screen dark / keypad locked / flip closed, plus its 15 s grace), it first calls
`gps_pm_idle(true)`: the engine gets LOC STOP at once (before the wakelock is released) and `GET` says
`RSVC_GPS_ST_PAUSED`.  When EL71 is busy again (key, flip opened, call...), the engine is started again by itself:
`STARTING` -> `SEARCH` -> `FIX` (warm start, usually seconds).  The ELF does nothing special; the last fix stays in
the struct (`fix_age_ms` grows).  With `EL71_SUSPEND=0` the engine is never paused.

## Session rules

- `GPS_OPEN` -> handle (> 0), up to `RSVC_GPS_MAX_SESSIONS` (4).  The engine runs while at least one handle is open
  (and EL71 is awake).  `-ENODEV`: no LOC service (PC / qemu).
- Call `GPS_GET` (or `GPS_SATS`) at least every 15 s: a handle silent for 15 s is closed by the runner (the ELF died);
  `GET` then answers `-EBADF` (open again if you were just slow).  ~1-2 polls per second is the intended rate.
- `GPS_CLOSE` in the ELF's `onclose`.  All sessions end when EL71 exits; if the runner is killed, the kernel closes
  its socket and the modem drops the client and its session.
- `EL71_RSVC_GPS=0` switches the service off (`RSVC_F_GPS` not set, ops -ENOSYS).

## Ops

| op | args | result |
|---|---|---|
| `RSVC_GPS_OPEN` 0x800 | - | handle / -ENODEV / -EMFILE |
| `RSVC_GPS_CLOSE` 0x801 | a1 = handle | 0 / -EBADF |
| `RSVC_GPS_GET` 0x802 | a1 = handle, a2 = `rsvc_gps_t *` (`.size` set) | `RSVC_GPS_ST_*` / -EBADF / -EFAULT |
| `RSVC_GPS_SATS` 0x803 | a1 = handle, a2 = `rsvc_gps_sat_t[]`, a3 = max entries | entries written (strongest first) |

States: `OFF` 0, `STARTING` 1, `SEARCH` 2 (engine on, no fix in the last 3 s), `FIX` 3, `PAUSED` 4 (EL71 idle),
`ERROR` 5 (engine refused / modem gone; retried every 10 s).

`rsvc_gps_t` (92 bytes; the runner writes at most `.size` bytes, so older/smaller structs stay valid):
`valid` (`RSVC_GPSV_*` bits for the fields below), `lat_e7`/`lon_e7` (degrees x 1e7, WGS-84), `alt_cm` (mean sea
level), `alt_ell_cm` (ellipsoid), `speed_cms`, `course_cdeg` (0..35999), `hacc_cm` (circular, ~1 sigma), `vacc_cm`,
`utc_ms_lo/hi` (Unix ms of the fix), `fix_age_ms` (0xFFFFFFFF = no fix this session), `hdop_x100`, `pdop_x100`,
`sats_used`, `sats_view` (heard, SNR > 0), `sats_known` (entries `SATS` gives), `tech` (`RSVC_GPST_*`), `fixes`,
`ttff_ms` (time to first fix of the current engine run), `run_ms` (since the engine (re)started).
Only the engine's final fixes ("session status success") are passed on; the coarse cell-based estimates it reports
while searching are dropped.

`rsvc_gps_sat_t` (12 bytes): `svid` (engine numbering: GPS 1..32, SBAS 33..64 / 120..158, GLONASS 65..96, QZSS
193..197, BeiDou 201..237, Galileo 301..336), `system` (`RSVC_GNSS_*`), `flags` (`RSVC_SAT_USED` in the last fix,
`_TRACKED`, `_EPH`, `_ALM`), `snr_x10` (dB-Hz x 10), `elev` (degrees, -128 unknown), `azim` (0..359, 0xFFFF unknown).

## Minimal ELF code

```c
#include "rsvc_proto.h"
extern const int __sys_switab_addres[] __attribute__((weak));
static rsvc_fn rs; static int gh;

static int gps_poll(rsvc_gps_t *g)            /* from a GBS timer, ~every 0.5-1 s */
{
    if (!rs) {
        uint32_t e = __sys_switab_addres ? (uint32_t)__sys_switab_addres[RSVC_SWI] : 0;
        if (e - RSVC_SLOT_LO >= RSVC_SLOT_HI - RSVC_SLOT_LO) return -1;       /* not on the runner */
        rsvc_info_t inf = { .size = sizeof inf };
        if (((rsvc_fn)e)(RSVC_PROBE, (uint32_t)&inf, 0, 0) < 1 || !(inf.features & RSVC_F_GPS)) return -1;
        rs = (rsvc_fn)e;
    }
    if (gh <= 0 && (gh = rs(RSVC_GPS_OPEN, 0, 0, 0)) <= 0) return gh;
    g->size = sizeof *g;
    int st = rs(RSVC_GPS_GET, gh, (uint32_t)g, 0);
    if (st == -RSVC_EBADF) gh = 0;                                              /* reopen next time */
    return st;                       /* RSVC_GPS_ST_FIX: g->lat_e7 / g->lon_e7 ... */
}
/* onclose: if (gh > 0) rs(RSVC_GPS_CLOSE, gh, 0, 0); */
```

Probe before the first use, not in a daemon's `main()` (the runner writes the entry ~0.1 s after ElfPack builds its
table).  Unit tests: `make test TESTS="gps_parse gps_session"` (runner/tests/test_gps.c).
