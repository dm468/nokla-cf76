/* hle_misc.c — small HLE stubs nobody else owned yet (added by M1-T5 to get past them in the image run; move them
 * to their owner's module when there is one).
 *   A0A94534 jvm_cache_flush (r0 = start, r1 = length): JVM code-cache flush, DESIGN §4.1 / M4 -> __clear_cache. */
#include <stdlib.h>
#include "hle.h"
#include "log.h"

/* diagnostics: EL71_JVM_STAT=1 -> top (lr, address, opcode, len) of the cache-flush calls + JVM options at exit */
#define JS 256
static struct { uint32_t lr, a, op, n, cnt; } js[JS];
static int js_on = -1;
static void js_dump(void)
{
    for (int k = 0; k < 40; k++) {
        int b = -1;
        for (int i = 0; i < JS; i++) if (js[i].cnt && (b < 0 || js[i].cnt > js[b].cnt)) b = i;
        if (b < 0) break;
        LOGI("jvm", "flush lr=%08x a=%08x op=%02x n=%u: %u", js[b].lr, js[b].a, js[b].op, js[b].n, js[b].cnt);
        js[b].cnt = 0;
    }
}

/* EL71_JVM_STAT also dumps the CLDC HI option variables (A0C6D884 table) at exit */
extern volatile uint32_t jvm_list_bad;
static void jvm_opts_dump(void)
{
    LOGI("jvm", "jvm_list_find: %u walks stopped at a wild node", jvm_list_bad);
    for (uint32_t e = 0xA0C6D884; e < 0xA0C6DA10; e += 12) {
        uint32_t name = *(volatile uint32_t *)(uintptr_t)(e + 4), var = *(volatile uint32_t *)(uintptr_t)(e + 8);
        LOGI("jvm", "opt %-32s = %d", (const char *)(uintptr_t)name, *(volatile int32_t *)(uintptr_t)var);
    }
}

static void hle_jvm_cache_flush(cpu_regs_t *r)
{
    uint32_t a = r->r[0], n = r->r[1];
    if (log_once(0x4A564D0000000000ull)) LOGD("hle", "jvm_cache_flush(%08x, %u) from lr=%08x", a, n, r->r[14]);
    if (js_on < 0) { js_on = getenv("EL71_JVM_STAT") != NULL; if (js_on) { at_exit_hook(js_dump); at_exit_hook(jvm_opts_dump); } }
    if (js_on) {
        uint32_t op = n <= 8 ? *(volatile uint8_t *)(uintptr_t)a : 0x100;
        uint32_t h = ((a * 2654435761u) ^ r->r[14]) % JS;
        for (int i = 0; i < 16; i++, h = (h + 1) % JS) {
            if (!js[h].cnt) { js[h].lr = r->r[14]; js[h].a = a; js[h].op = op; js[h].n = n; js[h].cnt = 1; break; }
            if (js[h].lr == r->r[14] && js[h].a == a) { js[h].cnt++; break; }
        }
    }
    /* bytecode quickening (the resolve handlers of getstatic/invoke* etc. in A0A91000-A0A93000 flush 3-5 bytes at the
     * bcp so that a Jazelle core refetches the rewritten opcode): here bytecodes are only ever read as data (BXJ = BX,
     * never Jazelle state), so there is nothing to flush; JIT code (other callers, larger ranges) still is. */
    if (n <= 8 && r->r[14] - 0xA0A91000u < 0x2000u) return;
    if (n && a + n > a) __builtin___clear_cache((char *)(uintptr_t)a, (char *)(uintptr_t)(a + n));
}
HLE_STUB("jvm_cache_flush", hle_jvm_cache_flush, 0);

/* A00BB740 (r0 = key pointer): linear search of a JVM/MIDP list: node = **(A00BBF34); while node: if
 * node[+8] == *key return node; node = node[+0x14]; return 0.  The firmware walks it through 5 calls per node
 * (A01920F8/A0199C80/A0C1FEA4/A01920CC); under JBenchmark the walk was ~15 % of the guest time.  Direct AAPCS leaf
 * on the guest stack.  A node pointer outside flash/RAM ends the walk (counted in jvm_list_bad). */
volatile uint32_t jvm_list_bad;
static uint32_t jvm_list_find(const volatile uint32_t *key)
{
    uint32_t k = *key;
    uint32_t node = *(volatile uint32_t *)(uintptr_t)*(volatile uint32_t *)0xA00BBF34u;
    while (node) {
        if ((node & 3) || !(node - 0xA0000000u < 0x04000000u || node - 0xA8000000u < 0x06000000u)) {
            jvm_list_bad++;
            return 0;
        }
        const volatile uint32_t *n = (const volatile uint32_t *)(uintptr_t)node;
        if (n[2] == k) return node;
        node = n[5];
    }
    return 0;
}
HLE_STUB("jvm_list_find", jvm_list_find, HLE_DIRECT);
