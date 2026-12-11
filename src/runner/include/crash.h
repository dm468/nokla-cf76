/* crash.h — firmware crash detection, crash report and the crash screen with Restart / Exit (src/crash.c).
 *
 * What counts as a crash (every one ends in crash_stop(); before this module they ended in runner_exit 3/4/2):
 *   - firmware SExit / assert: svc 2 (and svc 3 when the firmware made warnings fatal) = udf trap site SVC_SEXIT
 *     (trap.c on_ill); the module, code and text the firmware passes to SExit are decoded from the call site;
 *   - data abort: a load/store to an unmapped address (SIGSEGV "wild access", SIGBUS misaligned LDM/LDRD);
 *   - prefetch abort: a jump to an unmapped address;
 *   - undefined instruction: an instruction no hook emulates (unknown opcode, unhandled coprocessor op);
 *   - a missed svc (seccomp), the runner's own consistency checks of the Nucleus/IRQ emulation (STOP lines of
 *     nucleus.c / irqdeliver.c / hle.c), a call to an unbound HLE slot;
 *   - a runner bug (signal in host code) and die() after the guest started;
 *   - a hang: the OS tick counter TMD_System_Clock did not move for EL71_HANG_S seconds (default 60, 0 = off; not
 *     with --vtime), i.e. thread F is stuck with IRQs masked or inside host code.
 * Not a crash: EL71's own switch-off (exit 0), SIGINT/SIGTERM (el71.sh stop, session end: 128+sig), a firmware
 * software reset (exit 5), scenario quit.
 *
 * With --crash-screen[=S] (runh.sh: EL71 mode) a crash does not exit at once:
 *   1. crash-YYYYMMDD-HHMMSS.txt (reason, registers, stack, the last log lines) and .png (the last EL71 frame) are
 *      written to EL71_CRASH_DIR (default the --png directory, else the --log directory); only the newest
 *      EL71_CRASH_KEEP (default 10) reports are kept;
 *   2. the screen shows "EL71 crashed", the reason in plain words, PC/LR with function names (syms.tsv next to the
 *      --hle table, or EL71_SYMS), the faulting address, the time and the report path; soft keys Restart / Exit;
 *      the backlight goes on, vibra and torch off;
 *   3. Restart (left soft key, OK, green, pad A / Menu) -> runner exit EXIT_CRASH_RESTART (75): tools/phone/runh.sh
 *      starts the runner again with the same options without bringing KaiOS back.  Exit (right soft key, red, back,
 *      pad B / View) or no key for S seconds (default 60) -> the original exit code (3 guest / 4 runner bug /
 *      2 die): KaiOS comes back.  EL71_CRASH_RESTART=0 (runh.sh: restart budget used up) shows only Exit.
 * Memory dump (crashdump.h): crash-YYYYMMDD-HHMMSS.ram.gz next to the report, written by a background thread while
 * the screen runs (EL71_CRASH_DUMPS=N keeps N, default 2, 0 = off); without the screen only when EL71_CRASH_DUMPS is
 * set (PC runs), synchronously.
 * Exit hooks run in both cases (flash working copy fdatasync, card helper, modem, GPU socket, ...), as before.
 *
 * Tests: EL71_CRASH_TEST=abort|prefetch|undef|sexit|hang[@SECONDS] (default 30 s after the guest start) makes the
 * guest crash on purpose (a small code page at CRASH_TEST_PAGE; hang = IRQs masked + endless loop; set EL71_HANG_S
 * low).  EL71_UTC_OFFSET=+HHMM: time zone of the shown time (runh.sh passes `date +%z`; the static runner has no
 * Android tzdata). */
#pragma once
#include "el71.h"

#define EXIT_CRASH_RESTART 75
#define CRASH_TEST_PAGE    0x0F020000u

enum crash_kind {
    CK_NONE = 0,
    CK_SEXIT,          /* firmware error exit (SExit / assert) */
    CK_DATA_ABORT,     /* bad memory access */
    CK_PREFETCH_ABORT, /* jump to a bad address */
    CK_UNDEF,          /* unknown instruction */
    CK_MISSED_SVC,     /* system call the image patches missed */
    CK_FW_CHECK,       /* the runner's Nucleus / IRQ / HLE consistency checks */
    CK_HANG,           /* no OS tick */
    CK_RUNNER,         /* runner bug (signal in host code, die) */
    CK_NKINDS
};

typedef struct crash_info {
    int kind, exit_code;
    char what[200];            /* the STOP text of the log */
    cpu_regs_t r;
    bool has_regs, has_addr;
    uint32_t addr;             /* faulting data / jump address */
    /* SExit details (from the call site after the svc) */
    bool sx_ok;
    uint32_t sx_code, sx_type, sx_param, sx_module_id;
    char sx_module[40], sx_text[40];
    char pc_func[64], lr_func[64];
    char task[12];
    long long time;            /* wall clock (s since 1970, UTC) */
} crash_info_t;

/* trap.c: classification hint for the next crash_stop/guest_fatal (kind + faulting address) */
void crash_hint(int kind, uint32_t addr, bool has_addr);
/* pure: kind from the hint (if any) or the STOP text */
int  crash_classify(const char *what, int hint);
const char *crash_kind_title(int kind);      /* short plain-English reason line */
/* SExit call site at r->r[15] (udf in place of svc 2/3): run the argument set-up after it (mov/ldr/add up to the
 * BL to SExit) on a copy of the registers; fills sx_* of ci; false if the site does not look like that */
bool crash_sexit_decode(const cpu_regs_t *r, crash_info_t *ci);
/* symbol name for a flash address ("Name+0x1C"), "" if unknown; path NULL = the configured syms.tsv */
const char *crash_sym(uint32_t addr, char *buf, size_t n, const char *path);

/* fill the record for a crash (also used by unit tests through guest_fatal + trap_fatal_hook) */
void crash_capture(const cpu_regs_t *r, const char *what, int exit_code);
const crash_info_t *crash_last(void);

/* the end of every crash: report + screen (if enabled), then runner_exit(code or EXIT_CRASH_RESTART).  r may be NULL. */
NORETURN void crash_stop(const cpu_regs_t *r, const char *what, int exit_code);

/* main.c: --crash-screen[=S] (timeout S seconds); crash_init() before entering the guest: SIGUSR1 handler, hang
 * watchdog, crash test.  After it, die() on thread F also shows the screen. */
extern int crash_opt_screen;      /* 0 = off, else the timeout in seconds */
void crash_init(void);

/* screen layout (exposed for tests): draw the crash screen for ci into pix (LCD_W x LCD_H RGB565);
 * secs_left = countdown shown, restart = whether the Restart action is offered */
void crash_draw(uint16_t *pix, const crash_info_t *ci, const char *report, int secs_left, bool restart);
/* key -> action: 1 = restart, 2 = exit, 0 = none (EL71 key codes, input.h) */
int  crash_key_action(int code, bool restart);
