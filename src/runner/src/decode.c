/* decode.c — emulate faulting ARM/Thumb loads and stores through the guest bus (decode.h). */
#define _GNU_SOURCE
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "decode.h"
#include "dev.h"
#include "mem.h"
#include "log.h"
#include "trap.h"

uint32_t bus_cur_pc, bus_cur_lr;
int bus_host_access;   /* >0: accesses made by HLE stubs on the guest's behalf, not counted as traps */

/* ---------------- guest bus ---------------- */
static uint32_t rd_host(uint32_t a, unsigned size)
{
    switch (size) {
    case 1: return *(volatile uint8_t *)(uintptr_t)a;
    case 2: return *(volatile uint16_t *)(uintptr_t)a;
    default: return *(volatile uint32_t *)(uintptr_t)a;
    }
}

static void wr_host(uint32_t a, unsigned size, uint32_t v)
{
    switch (size) {
    case 1: *(volatile uint8_t *)(uintptr_t)a = v; break;
    case 2: *(volatile uint16_t *)(uintptr_t)a = v; break;
    default: *(volatile uint32_t *)(uintptr_t)a = v; break;
    }
}

static void unknown_mmio(uint32_t addr, unsigned size, bool wr, uint32_t val)
{
    if (!bus_host_access) pc_count_addr(TK_MMIO, bus_cur_pc, addr);
    if (!log_once(((uint64_t)bus_cur_pc << 32) | (addr & ~1u) | wr)) return;
    if (wr) LOGW("mmio", "unknown W%u %08x <- %08x pc=%08x", size * 8, addr, val, bus_cur_pc);
    else LOGW("mmio", "unknown R%u %08x pc=%08x", size * 8, addr, bus_cur_pc);
}

/* C8000000..EFFFFFFF: nothing on the PMB8876 bus (EBU CS at C0000000 is 8 MB, peripherals from F0000000).  An access
 * there is a wild pointer (e.g. a NULL object whose field read returned an ITCM vector-table word "e59fd07c", user
 * crash 2026-12-11 23:28): a data abort / crash report at the guilty pc, not a silent 0 (the firmware then ran on,
 * walked 2400 such bytes and restarted itself in-process).  EL71_MMIO_WILD=0: the old silent read-as-zero. */
static int wild_hole = -1;
static inline bool in_hole(uint32_t addr)
{
    if (addr < 0xC8000000u || addr >= 0xF0000000u) return false;
    if (wild_hole < 0) { const char *e = getenv("EL71_MMIO_WILD"); wild_hole = !(e && !strcmp(e, "0")); }
    return wild_hole;
}

bool bus_read(uint32_t addr, unsigned size, uint32_t *val)
{
    if (addr < lowshadow_limit) {
        uint32_t v = 0;
        memcpy(&v, &itcm_shadow[addr], addr + size <= lowshadow_limit ? size : lowshadow_limit - addr);
        *val = v;
        pc_count(TK_ITCM_DATA, bus_cur_pc);
        return true;
    }
    uint32_t fa = mmio_fold(addr);
    mmio_region_t *m = (mmio_region_t *)mmio_find(fa);
    if (m) {
        m->nread++;
        if (!bus_host_access) pc_count_addr(TK_MMIO, bus_cur_pc, addr);
        *val = m->ops->read ? m->ops->read(m->opaque, fa - m->base, size) : 0;
        LOGT("mmio", "R%u %08x (%s+%x) = %08x pc=%08x", size * 8, addr, m->name, fa - m->base, *val, bus_cur_pc);
        return true;
    }
    if (mem_readable(addr, size)) { *val = rd_host(addr, size); return true; }
    if (in_hole(addr)) { unknown_mmio(addr, size, false, 0); return false; }
    if (addr >= MMIO_LO) { unknown_mmio(addr, size, false, 0); *val = 0; return true; }
    return false;
}

bool bus_write(uint32_t addr, unsigned size, uint32_t val)
{
    if (size == 1) val &= 0xFF;
    else if (size == 2) val &= 0xFFFF;
    if (addr < lowshadow_limit) {
        memcpy(&itcm_shadow[addr], &val, addr + size <= lowshadow_limit ? size : lowshadow_limit - addr);
        pc_count(TK_ITCM_DATA, bus_cur_pc);
        return true;
    }
    uint32_t fa = mmio_fold(addr);
    mmio_region_t *m = (mmio_region_t *)mmio_find(fa);
    if (m) {
        m->nwrite++;
        if (!bus_host_access) pc_count_addr(TK_MMIO, bus_cur_pc, addr);
        LOGT("mmio", "W%u %08x (%s+%x) <- %08x pc=%08x", size * 8, addr, m->name, fa - m->base, val, bus_cur_pc);
        if (m->ops->write) m->ops->write(m->opaque, fa - m->base, val, size);
        return true;
    }
    if (mem_writable(addr, size)) { wr_host(addr, size, val); return true; }
    if (in_hole(addr)) { unknown_mmio(addr, size, true, val); return false; }
    if (addr >= MMIO_LO) { unknown_mmio(addr, size, true, val); return true; }
    return false;
}

/* ---------------- helpers ---------------- */
static uint32_t bad_addr;

static void set_pc_interwork(cpu_regs_t *r, uint32_t v)
{
    if (v & 1) { r->cpsr |= CPSR_T; r->r[15] = v & ~1u; }
    else { r->cpsr &= ~CPSR_T; r->r[15] = v & ~3u; }
}

static inline uint32_t sext(uint32_t v, unsigned bits) { uint32_t m = 1u << (bits - 1); return (v ^ m) - m; }

#define RD(a, s, v) do { if (!bus_read((a), (s), (v))) { bad_addr = (a); return DEC_BUSFAULT; } } while (0)
#define WR(a, s, v) do { if (!bus_write((a), (s), (v))) { bad_addr = (a); return DEC_BUSFAULT; } } while (0)

static uint32_t shift_imm(uint32_t v, unsigned type, unsigned amt, uint32_t cpsr)
{
    switch (type) {
    case 0: return amt ? v << amt : v;                                   /* LSL */
    case 1: return amt ? v >> amt : 0;                                   /* LSR #32 when 0 */
    case 2: return amt ? (uint32_t)((int32_t)v >> amt) : (uint32_t)((int32_t)v >> 31);
    default:                                                             /* ROR / RRX */
        if (amt) return (v >> amt) | (v << (32 - amt));
        return ((cpsr >> 29) & 1) << 31 | (v >> 1);
    }
}

/* ---------------- ARM ---------------- */
static int exec_arm(cpu_regs_t *r, uint32_t insn)
{
    uint32_t *R = r->r, pc = R[15];
    unsigned rn = (insn >> 16) & 15, rd = (insn >> 12) & 15;
    uint32_t base = rn == 15 ? pc + 8 : R[rn];
    bool P = insn >> 24 & 1, U = insn >> 23 & 1, W = insn >> 21 & 1, L = insn >> 20 & 1;

    if ((insn & 0x0C000000) == 0x04000000) {                 /* LDR/STR/LDRB/STRB */
        bool I = insn >> 25 & 1, B = insn >> 22 & 1;
        if (I && (insn & 0x10)) return DEC_UNSUPPORTED;      /* media space / undefined */
        uint32_t off = I ? shift_imm(R[insn & 15] + ((insn & 15) == 15 ? 8 : 0), (insn >> 5) & 3, (insn >> 7) & 31, r->cpsr)
                         : (insn & 0xFFF);
        uint32_t ea = U ? base + off : base - off, addr = P ? ea : base;
        uint32_t v;
        if (L) {
            RD(addr, B ? 1 : 4, &v);
            if (!P || W) R[rn] = ea;
            if (rd == 15) { set_pc_interwork(r, v); return DEC_OK; }
            R[rd] = v;
        } else {
            v = rd == 15 ? pc + 8 : R[rd];
            WR(addr, B ? 1 : 4, v);
            if (!P || W) R[rn] = ea;
        }
        R[15] = pc + 4;
        return DEC_OK;
    }
    if ((insn & 0x0FB00FF0) == 0x01000090) {                 /* SWP/SWPB */
        bool B = insn >> 22 & 1;
        uint32_t old;
        RD(base, B ? 1 : 4, &old);
        WR(base, B ? 1 : 4, R[insn & 15]);
        R[rd] = old;
        R[15] = pc + 4;
        return DEC_OK;
    }
    if ((insn & 0x0E000090) == 0x00000090 && (insn & 0x60)) { /* LDRH/STRH/LDRSB/LDRSH/LDRD/STRD */
        unsigned sh = (insn >> 5) & 3;
        uint32_t off = (insn & (1u << 22)) ? (((insn >> 4) & 0xF0) | (insn & 0xF)) : R[insn & 15];
        uint32_t ea = U ? base + off : base - off, addr = P ? ea : base;
        uint32_t v, v2;
        if (L) {
            if (sh == 1) { RD(addr, 2, &v); }
            else if (sh == 2) { RD(addr, 1, &v); v = sext(v, 8); }
            else { RD(addr, 2, &v); v = sext(v, 16); }
            if (!P || W) R[rn] = ea;
            R[rd] = v;
        } else if (sh == 1) {                                /* STRH */
            WR(addr, 2, rd == 15 ? pc + 8 : R[rd]);
            if (!P || W) R[rn] = ea;
        } else if (sh == 2) {                                /* LDRD */
            if (rd & 1) return DEC_UNSUPPORTED;
            RD(addr, 4, &v);
            RD(addr + 4, 4, &v2);
            if (!P || W) R[rn] = ea;
            R[rd] = v;
            R[rd + 1] = v2;
        } else {                                             /* STRD */
            if (rd & 1) return DEC_UNSUPPORTED;
            WR(addr, 4, R[rd]);
            WR(addr + 4, 4, R[rd + 1]);
            if (!P || W) R[rn] = ea;
        }
        R[15] = pc + 4;
        return DEC_OK;
    }
    if ((insn & 0x0E000000) == 0x08000000) {                 /* LDM/STM */
        uint32_t list = insn & 0xFFFF;
        bool S = insn >> 22 & 1;
        unsigned n = __builtin_popcount(list);
        if (!n) return DEC_UNSUPPORTED;
        if (S && L && (list & 0x8000)) return DEC_UNSUPPORTED;   /* exception return: not in user mode */
        uint32_t start = U ? (P ? base + 4 : base) : (P ? base - 4 * n : base - 4 * n + 4);
        uint32_t wb = U ? base + 4 * n : base - 4 * n;
        uint32_t a = start, vals[16], newpc = 0;
        bool loadpc = false;
        if (L) {
            for (int i = 0; i < 16; i++)
                if (list & (1u << i)) { RD(a, 4, &vals[i]); a += 4; }
            if (W) R[rn] = wb;
            for (int i = 0; i < 15; i++) if (list & (1u << i)) R[i] = vals[i];
            if (list & 0x8000) { loadpc = true; newpc = vals[15]; }
        } else {
            for (int i = 0; i < 16; i++)
                if (list & (1u << i)) { WR(a, 4, i == 15 ? pc + 8 : R[i]); a += 4; }
            if (W) R[rn] = wb;
        }
        if (loadpc) set_pc_interwork(r, newpc);
        else R[15] = pc + 4;
        return DEC_OK;
    }
    return DEC_UNSUPPORTED;
}

/* ---------------- Thumb ---------------- */
static int exec_thumb(cpu_regs_t *r, uint16_t i)
{
    uint32_t *R = r->r, pc = R[15], v;
    unsigned rd = i & 7, rn = (i >> 3) & 7;

    if ((i & 0xF000) == 0x5000) {                            /* register offset */
        uint32_t addr = R[rn] + R[(i >> 6) & 7];
        switch ((i >> 9) & 7) {
        case 0: WR(addr, 4, R[rd]); break;
        case 1: WR(addr, 2, R[rd]); break;
        case 2: WR(addr, 1, R[rd]); break;
        case 3: RD(addr, 1, &v); R[rd] = sext(v, 8); break;
        case 4: RD(addr, 4, &v); R[rd] = v; break;
        case 5: RD(addr, 2, &v); R[rd] = v; break;
        case 6: RD(addr, 1, &v); R[rd] = v; break;
        case 7: RD(addr, 2, &v); R[rd] = sext(v, 16); break;
        }
    } else if ((i & 0xE000) == 0x6000) {                     /* LDR/STR(B) imm5 */
        bool B = i >> 12 & 1, L = i >> 11 & 1;
        uint32_t addr = R[rn] + ((i >> 6) & 31) * (B ? 1 : 4);
        if (L) { RD(addr, B ? 1 : 4, &v); R[rd] = v; }
        else WR(addr, B ? 1 : 4, R[rd]);
    } else if ((i & 0xF000) == 0x8000) {                     /* LDRH/STRH imm5 */
        uint32_t addr = R[rn] + ((i >> 6) & 31) * 2;
        if (i & 0x800) { RD(addr, 2, &v); R[rd] = v; }
        else WR(addr, 2, R[rd]);
    } else if ((i & 0xF000) == 0x9000) {                     /* SP-relative */
        unsigned d = (i >> 8) & 7;
        uint32_t addr = R[13] + (i & 0xFF) * 4;
        if (i & 0x800) { RD(addr, 4, &v); R[d] = v; }
        else WR(addr, 4, R[d]);
    } else if ((i & 0xF800) == 0x4800) {                     /* LDR literal */
        unsigned d = (i >> 8) & 7;
        RD(((pc + 4) & ~3u) + (i & 0xFF) * 4, 4, &v);
        R[d] = v;
    } else if ((i & 0xF600) == 0xB400) {                     /* PUSH / POP */
        uint32_t list = i & 0xFF;
        bool L = i >> 11 & 1, extra = i >> 8 & 1;
        unsigned n = __builtin_popcount(list) + extra;
        if (!L) {
            uint32_t a = R[13] - 4 * n;
            for (int k = 0; k < 8; k++) if (list & (1u << k)) { WR(a, 4, R[k]); a += 4; }
            if (extra) WR(a, 4, R[14]);
            R[13] -= 4 * n;
        } else {
            uint32_t a = R[13], vals[9];
            for (int k = 0; k < 8; k++) if (list & (1u << k)) { RD(a, 4, &vals[k]); a += 4; }
            if (extra) RD(a, 4, &vals[8]);
            for (int k = 0; k < 8; k++) if (list & (1u << k)) R[k] = vals[k];
            R[13] += 4 * n;
            if (extra) { set_pc_interwork(r, vals[8]); return DEC_OK; }
        }
    } else if ((i & 0xF000) == 0xC000) {                     /* LDMIA/STMIA Rn! */
        unsigned b = (i >> 8) & 7;
        uint32_t list = i & 0xFF, a = R[b];
        if (!list) return DEC_UNSUPPORTED;
        if (i & 0x800) {
            uint32_t vals[8];
            for (int k = 0; k < 8; k++) if (list & (1u << k)) { RD(a, 4, &vals[k]); a += 4; }
            R[b] = a;
            for (int k = 0; k < 8; k++) if (list & (1u << k)) R[k] = vals[k];
        } else {
            uint32_t orig = R[b];
            for (int k = 0; k < 8; k++) if (list & (1u << k)) { WR(a, 4, k == (int)b ? orig : R[k]); a += 4; }
            R[b] = a;
        }
    } else {
        return DEC_UNSUPPORTED;
    }
    R[15] = pc + 2;
    return DEC_OK;
}

uint32_t bus_cur_sp;	/* guest sp of the instruction being emulated (debug: EL71_DSP_CMDLOG=2 call stacks) */
int decode_exec_mem(cpu_regs_t *r, uint32_t fault_addr)
{
    uint32_t pc = r->r[15];
    bool thumb = r->cpsr & CPSR_T;
    /* the faulting insn was being executed, so its page is mapped and readable */
    bus_cur_pc = pc;
    bus_cur_lr = r->r[14];
    bus_cur_sp = r->r[13];
    bad_addr = 0;
    int rc = thumb ? exec_thumb(r, *(uint16_t *)(uintptr_t)pc) : exec_arm(r, *(uint32_t *)(uintptr_t)pc);
    if (rc == DEC_BUSFAULT) {
        /* registers may be partially updated only for multi-word ops that crossed into a wild page */
        LOGE("trap", "bus fault: pc=%08x fault_addr=%08x wild=%08x", pc, fault_addr, bad_addr);
    }
    return rc;
}

const char *decode_insn_str(uint32_t pc, bool thumb, char *buf, size_t n)
{
    if (!mem_readable(pc, thumb ? 2 : 4)) snprintf(buf, n, "%s <unreadable>", thumb ? "THUMB" : "ARM");
    else if (thumb) snprintf(buf, n, "THUMB %04x", *(uint16_t *)(uintptr_t)pc);
    else snprintf(buf, n, "ARM %08x", *(uint32_t *)(uintptr_t)pc);
    return buf;
}
