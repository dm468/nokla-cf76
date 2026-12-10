/* hle.c — HLE slot table at 0x0F000000, stub registry, hle.tsv binding, host<->guest calls (hle.h). */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <setjmp.h>
#include <sys/mman.h>
#include "hle.h"
#include "mem.h"
#include "log.h"
#include "trap.h"

typedef struct hle_frame {
    cpu_regs_t regs;
    uint32_t slot;
    uint32_t saved_hsp;
    uint32_t pad;
} hle_frame_t;
_Static_assert(sizeof(hle_frame_t) == 80, "frame layout shared with hle_asm.S");

extern char hle_entry_table[];
uint32_t hle_host_sp;
void *hle_slot_fn[HLE_NSLOTS];
uint8_t hle_slot_flags[HLE_NSLOTS];
uint32_t hle_slot_count[HLE_NSLOTS];
volatile uint32_t hle_depth;
/* guest d0-d15 + FPSCR, saved by hle_asm.S on every entry from guest code, reloaded on the way back */
uint32_t hle_guest_vfp[HLE_VFP_WORDS] __attribute__((aligned(8)));
static const char *slot_name[HLE_NSLOTS];
static void *slot_target[HLE_NSLOTS];

extern const hle_stub_t __start_el71_hle[] __attribute__((weak));
extern const hle_stub_t __stop_el71_hle[] __attribute__((weak));

uint32_t hle_slot_addr(unsigned slot) { return HLE_SLOT_ADDR(slot); }

int hle_slot_of_addr(uint32_t addr)
{
    addr &= ~1u;
    if (addr < HLE_SLOT_BASE || addr >= HLE_SLOT_BASE + 8 * HLE_NSLOTS || (addr & 7)) return -1;
    return (addr - HLE_SLOT_BASE) / 8;
}

const char *hle_slot_name(unsigned slot) { return slot < HLE_NSLOTS && slot_name[slot] ? slot_name[slot] : "?"; }

const hle_stub_t *hle_find_stub(const char *name)
{
    if (!__start_el71_hle) return NULL;
    for (const hle_stub_t *s = __start_el71_hle; s < __stop_el71_hle; s++)
        if (!strcmp(s->name, name)) return s;
    return NULL;
}

static void write_slot(unsigned slot, void *target)
{
    uint32_t *w = (uint32_t *)(uintptr_t)HLE_SLOT_ADDR(slot);
    if (mprotect((void *)HLE_SLOT_BASE, 0x1000, PROT_READ | PROT_WRITE)) die("hle: mprotect slots RW");
    w[0] = 0xE51FF004;                  /* ldr pc, [pc, #-4] */
    w[1] = (uint32_t)(uintptr_t)target;
    if (mprotect((void *)HLE_SLOT_BASE, 0x1000, PROT_READ | PROT_EXEC)) die("hle: mprotect slots RX");
    __builtin___clear_cache((char *)w, (char *)(w + 2));
    slot_target[slot] = target;
}

int hle_bind_fn(unsigned slot, void *fn, unsigned flags, const char *name)
{
    if (slot >= HLE_NSLOTS || !fn) { LOGE("hle", "bad bind slot %u (%s)", slot, name); return -1; }
    slot_name[slot] = name;
    hle_slot_flags[slot] = flags;
    if (flags & HLE_DIRECT) {
        hle_slot_fn[slot] = NULL;
        write_slot(slot, fn);
    } else {
        hle_slot_fn[slot] = fn;
        write_slot(slot, hle_entry_table + 8 * slot);
    }
    LOGD("hle", "slot %3u @%08x -> %s%s", slot, HLE_SLOT_ADDR(slot), name, (flags & HLE_DIRECT) ? " (direct)" : "");
    return 0;
}

int hle_bind(unsigned slot, const char *stub_name)
{
    const hle_stub_t *s = hle_find_stub(stub_name);
    if (!s) return -1;
    return hle_bind_fn(slot, s->fn, s->flags, s->name);
}

/* ---- default handlers ---- */
static void hle_unbound(cpu_regs_t *r)
{
    hle_frame_t *f = (hle_frame_t *)r;
    char what[160];
    snprintf(what, sizeof what, "call to unbound HLE slot %u (%s) from lr=%08x", f->slot, hle_slot_name(f->slot),
             r->r[14]);
    pc_count(TK_HLE, HLE_SLOT_ADDR(f->slot));
    guest_fatal(r, what, false);   /* returns only if a test hook redirected the guest */
}

struct call_rec {
    jmp_buf jb;
    uint32_t ret;
    uint32_t saved_hsp;
    struct call_rec *prev;
};
static struct call_rec *call_top;

static void hle_ret_host(cpu_regs_t *r)
{
    if (!call_top) die("hle: guest returned to host with no pending hle_call_guest (r0=%08x)", r->r[0]);
    call_top->ret = r->r[0];
    hle_depth--;
    _longjmp(call_top->jb, 1);
}

uint32_t hle_call_guest(uint32_t pc, const uint32_t *args, int nargs, uint32_t sp)
{
    struct call_rec rec;
    rec.prev = call_top;
    rec.saved_hsp = hle_host_sp;
    rec.ret = 0;
    call_top = &rec;
    if (!_setjmp(rec.jb)) {
        cpu_regs_t r;
        memset(&r, 0, sizeof r);
        for (int i = 0; i < nargs && i < 4; i++) r.r[i] = args[i];
        r.r[13] = sp;
        r.r[14] = HLE_SLOT_ADDR(HLE_SLOT_RET_HOST);
        r.r[15] = pc & ~1u;
        r.cpsr = (pc & 1) ? CPSR_T : 0;
        hle_enter_guest(&r);
    }
    call_top = rec.prev;
    hle_host_sp = rec.saved_hsp;
    return rec.ret;
}

void hle_init(void)
{
    mem_map_anon(HLE_SLOT_BASE, 0x1000, PROT_READ | PROT_WRITE | PROT_EXEC, "hle-slots");
    for (unsigned i = 0; i < HLE_NSLOTS; i++) {
        hle_slot_fn[i] = (void *)hle_unbound;
        hle_slot_flags[i] = 0;
        uint32_t *w = (uint32_t *)(uintptr_t)HLE_SLOT_ADDR(i);
        w[0] = 0xE51FF004;
        w[1] = (uint32_t)(uintptr_t)(hle_entry_table + 8 * i);
    }
    mprotect((void *)HLE_SLOT_BASE, 0x1000, PROT_READ | PROT_EXEC);
    mem_note(HLE_SLOT_BASE, 0x1000, PROT_READ | PROT_EXEC, "hle-slots");
    __builtin___clear_cache((char *)HLE_SLOT_BASE, (char *)HLE_SLOT_BASE + 0x1000);
    hle_bind_fn(HLE_SLOT_RET_HOST, (void *)hle_ret_host, 0, "<return-to-host>");
    int n = __start_el71_hle ? (int)(__stop_el71_hle - __start_el71_hle) : 0;
    LOGI("hle", "slot table at %08x, %d stubs registered", HLE_SLOT_BASE, n);
}

/* patches/hle.tsv: tab/space separated, '#' comments.  If a header line names columns, "slot" and
 * "name"/"stub" are found by name; otherwise columns are: addr mode slot name ... */
int hle_load_tsv(const char *path)
{
    FILE *f = fopen(path, "r");
    if (!f) { LOGW("hle", "%s: not found, no HLE slots bound", path); return -1; }
    char line[1024];
    int col_slot = 2, col_name = 3, bound = 0, missing = 0, lineno = 0;
    while (fgets(line, sizeof line, f)) {
        lineno++;
        char *p = line;
        while (*p == ' ' || *p == '\t') p++;
        if (*p == '#') {                                  /* comment; "# addr<TAB>mode<TAB>slot..." is the header */
            p++;
            while (*p == ' ' || *p == '\t') p++;
            if (strncasecmp(p, "addr", 4) || (p[4] != '\t' && p[4] != ' ') || !strstr(p, "slot")) continue;
        } else if (*p == '\n' || !*p) continue;
        char *cols[16];
        int nc = 0;
        for (char *tok = strtok(p, " \t\r\n"); tok && nc < 16; tok = strtok(NULL, " \t\r\n")) cols[nc++] = tok;
        if (nc < 2) continue;
        bool header = false;
        for (int i = 0; i < nc; i++)
            if (!strcasecmp(cols[i], "slot") && !strcasecmp(cols[0], "addr")) {
                header = true;
                col_slot = i;
            }
        if (header) {
            for (int i = 0; i < nc; i++)
                if (!strcasecmp(cols[i], "name") || !strcasecmp(cols[i], "stub")) col_name = i;
            continue;
        }
        if (nc <= col_slot || nc <= col_name) continue;
        if (!strcmp(cols[col_slot], "-")) continue;      /* RET rows: patched in the image, no slot */
        char *end;
        unsigned long slot = strtoul(cols[col_slot], &end, 0);
        if (*end || slot >= HLE_NSLOTS) { LOGW("hle", "%s:%d: bad slot '%s'", path, lineno, cols[col_slot]); continue; }
        if (slot >= HLE_SLOT_RESERVED_LO) { LOGE("hle", "%s:%d: slot %lu is reserved for the runner", path, lineno, slot); continue; }
        char *name = strdup(cols[col_name]);
        if (hle_bind(slot, name) == 0) bound++;
        else {
            slot_name[slot] = name;   /* unbound handler will report the name */
            missing++;
            LOGD("hle", "slot %lu: no stub '%s' in this runner (call will stop the guest)", slot, name);
        }
    }
    fclose(f);
    LOGI("hle", "%s: %d slots bound, %d without stub yet", path, bound, missing);
    return bound;
}

void hle_dump_counts(int lvl)
{
    for (unsigned i = 0; i < HLE_NSLOTS; i++)
        if (hle_slot_count[i])
            log_msg(lvl, "hle", "slot %3u %-28s calls %10u", i, hle_slot_name(i), hle_slot_count[i]);
}
