#!/usr/bin/env python3
"""B-scan.py: census of EL71v45 instructions that cannot run as-is in Linux user mode (ARMv7/ARMv8-AArch32).

Linear sweep with arm-none-eabi-objdump (-m armv5te), one streaming pass per instruction set, kept only inside
fwsrc/fw/functions.tsv bodies of that mode (odd = THUMB, [start, start+size)). Words that are PC-relative literal
targets (ldr rX,[pc,#..]) of the same pass are dropped as data. Plus the code copied to internal SRAM at boot
(A0548798: A12DD5B8 -> 0x0 len 0xC70, A12DE228 -> 0x1400 len 0x43C), which has no entries in functions.tsv.
Output: B-insn-sites.tsv (one line per site) and a count summary on stdout. Memory: < 100 MB.
usage: B-scan.py [flash] [outdir]
"""
import bisect, os, re, subprocess, sys, collections

B = os.environ.get('EL71_BUILDS', os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
FLASH = sys.argv[1] if len(sys.argv) > 1 else B + '/flashes/EL71v45.bin'
OUT = sys.argv[2] if len(sys.argv) > 2 else os.path.dirname(os.path.abspath(__file__))
BASE = 0xA0000000

NAMES = {}
for l in open(B + '/fwsrc/fw/names.tsv', encoding='utf-8'):
    f = l.rstrip('\n').split('\t')
    if len(f) >= 2:
        NAMES[int(f[0], 16)] = f[1]
for l in open(B + '/fwsrc/fw/nucleus.tsv', encoding='utf-8'):
    if not l.startswith('#'):
        f = l.split('\t')
        NAMES[int(f[0], 16)] = f[1]
FUNCS = {0: [], 1: []}
for l in open(B + '/fwsrc/fw/functions.tsv', encoding='utf-8'):
    if l.startswith('#'):
        continue
    f = l.split('\t')
    a = int(f[0], 16)
    sz = int(f[2]) if f[2].isdigit() else 0
    if BASE <= a < 0xA2000000 and sz > 1:
        FUNCS[a & 1].append((a & ~1, (a & ~1) + sz))
for m in FUNCS:
    FUNCS[m].sort()
RAN = set(int(x, 16) for x in open(B + '/fwsrc/fw/ran-stock.txt').read().split())
KERNEL = (0xA0096000, 0xA00A4000)

CP15 = {  # (CRn, opc1, CRm, opc2) -> meaning, ARM926EJ-S
    (0, 0, 0, 0): 'ID', (0, 0, 0, 1): 'cache type', (0, 0, 0, 2): 'TCM status',
    (1, 0, 0, 0): 'SCTLR (MMU/cache/align enable)', (2, 0, 0, 0): 'TTBR', (3, 0, 0, 0): 'DACR (domain)',
    (5, 0, 0, 0): 'DFSR', (5, 0, 0, 1): 'IFSR', (6, 0, 0, 0): 'FAR',
    (7, 0, 0, 4): 'WFI (wait for interrupt)', (7, 0, 5, 0): 'I-cache invalidate all', (7, 0, 5, 1): 'I-cache inv MVA',
    (7, 0, 5, 2): 'I-cache inv set/way', (7, 0, 6, 0): 'D-cache invalidate all', (7, 0, 6, 1): 'D-cache inv MVA',
    (7, 0, 6, 2): 'D-cache inv set/way', (7, 0, 7, 0): 'I+D cache invalidate all',
    (7, 0, 10, 1): 'D-cache clean MVA', (7, 0, 10, 2): 'D-cache clean set/way', (7, 0, 10, 3): 'D-cache test&clean',
    (7, 0, 10, 4): 'drain write buffer', (7, 0, 13, 1): 'I-cache prefetch MVA',
    (7, 0, 14, 1): 'D-cache clean+inv MVA', (7, 0, 14, 2): 'D-cache clean+inv set/way',
    (7, 0, 14, 3): 'D-cache test&clean&inv',
    (8, 0, 7, 0): 'TLB invalidate all', (8, 0, 5, 0): 'I-TLB invalidate', (8, 0, 5, 1): 'I-TLB inv MVA',
    (8, 0, 6, 0): 'D-TLB invalidate', (8, 0, 6, 1): 'D-TLB inv MVA', (8, 0, 7, 1): 'TLB inv MVA',
    (9, 0, 0, 0): 'D-cache lockdown', (9, 0, 0, 1): 'I-cache lockdown', (9, 0, 1, 0): 'D-TCM region',
    (9, 0, 1, 1): 'I-TCM region', (10, 0, 0, 0): 'TLB lockdown', (13, 0, 0, 0): 'FCSE PID',
    (13, 0, 0, 1): 'context ID', (15, 0, 1, 0): 'test/debug override', (15, 0, 0, 0): 'test/debug',
}


def cp15_group(crn):
    return {0: 'id', 1: 'control', 2: 'mmu-ttbr', 3: 'domain', 5: 'fault-status', 6: 'fault-addr',
            7: 'cache/wfi', 8: 'tlb', 9: 'cache-lockdown/tcm', 10: 'tlb-lockdown', 13: 'pid',
            15: 'test/debug'}.get(crn, 'cp15-other')


COPRE = re.compile(r'(?:p)?(\d+), (\d+), (\w+), c?r?(\d+), c?r?(\d+)(?:, \{?(\d+)\}?)?')


def classify(mn, ops, raw, mode, a):
    """-> (category, detail) or None"""
    if mode == 0 and len(raw) == 8:
        w = int(raw, 16)
        if w & 0x0FFFFFF0 == 0x012FFF20:
            return 'BXJ', 'r%d' % (w & 15)
    if not mn and 'UNDEFINED' in ops:
        return 'UNDEF', ops
    m = mn.rstrip('.nw')
    base = re.sub(r'(eq|ne|cs|cc|hs|lo|mi|pl|vs|vc|hi|ls|ge|lt|gt|le|al)$', '', m) if len(m) > 3 else m
    if m.startswith('mrs'):
        return ('MRS_SPSR' if 'SPSR' in ops else 'MRS_CPSR'), ops
    if m.startswith('msr'):
        fld = ops.split(',')[0]
        if fld.startswith('SPSR'):
            return 'MSR_SPSR', ops
        f2 = fld.split('_')[1] if '_' in fld else 'fc'
        if set(f2) <= set('fg') or fld in ('APSR_nzcvq', 'APSR_g', 'APSR_nzcvqg'):
            return 'MSR_CPSR_flags', ops
        return 'MSR_CPSR_ctl', ops
    if re.match(r'(mcr2?|mrc2?|mcrr2?|mrrc2?|cdp2?|ldc2?l?|stc2?l?)', base):
        kind = re.match(r'(mcrr|mrrc|mcr|mrc|cdp|ldc|stc)', base).group(1)
        cm = re.match(r'p?(\d+),', ops)
        cp = int(cm.group(1)) if cm else -1
        det = ops
        if cp == 15 and kind in ('mcr', 'mrc'):
            mm = COPRE.match(ops)
            if mm:
                opc1, crn, crm, opc2 = int(mm.group(2)), int(mm.group(4)), int(mm.group(5)), int(mm.group(6) or 0)
                det = '%s c%d,%d,c%d,%d %s' % (kind, crn, opc1, crm, opc2,
                                               CP15.get((crn, opc1, crm, opc2), '?'))
                return 'CP15_' + cp15_group(crn), det
        return 'CP%d_%s' % (cp, kind), det
    if base in ('svc', 'swi'):
        return 'SVC', ops
    if base == 'bxj':
        return 'BXJ', ops
    if base in ('swp', 'swpb'):
        return 'SWP', mn + ' ' + ops
    if base == 'bkpt':
        return 'BKPT', ops
    if base in ('udf',) or 'UNDEFINED' in mn or 'UNPREDICTABLE' in ops or mn.startswith('.'):
        return 'UNDEF', mn + ' ' + ops
    if base in ('cps', 'cpsid', 'cpsie', 'srs', 'rfe', 'setend', 'wfi', 'wfe', 'sev', 'yield'):
        return 'V6PLUS_' + base, ops
    if mode == 0:
        if (base.startswith('ldm') or base.startswith('stm') or base in ('pop', 'push')) and ops.endswith('^'):
            return ('LDM_EXC_RETURN' if base.startswith('ldm') and 'pc' in ops else 'LDM_STM_USERBANK'), mn + ' ' + ops
        if re.match(r'(mov|sub|add|adc|sbc|rsb|rsc|and|orr|eor|bic|mvn)s', m) and ops.startswith('pc,'):
            return 'DP_S_PC_EXC_RETURN', mn + ' ' + ops
        if (base.startswith('stm') or base == 'push') and not ops.endswith('^') and re.search(r'\bpc\}', ops) \
                or re.match(r'str(b|h)?$', base) and ops.startswith('pc,'):
            return 'STORE_PC', mn + ' ' + ops
        if base in ('ldrd', 'strd'):
            return 'LDRD_STRD', mn + ' ' + ops
        if base.startswith('ldm') and '!' in ops:
            rb = ops.split('!')[0]
            regs = ops[ops.find('{') + 1:ops.find('}')]
            if expand(regs) and rb in expand(regs):
                return 'LDM_WB_BASE_IN_LIST', mn + ' ' + ops
        if re.match(r'(mov|add|sub|orr|bic|and|eor)$', base) and ops.startswith('pc,') and not ops.startswith('pc, lr'):
            if re.match(r'pc, pc, r\d+, lsl #2', ops) or ops.startswith('pc, pc,'):
                return 'ALU_PC_JUMPTABLE', mn + ' ' + ops
            return 'ALU_WRITE_PC_REG', mn + ' ' + ops
    else:
        if base == 'bx' and ops == 'pc' and a & 2:
            return 'BX_PC_UNALIGNED', ops
    return None


def expand(regs):
    out = []
    for r in regs.split(','):
        r = r.strip()
        if '-' in r:
            x, y = r.split('-')
            try:
                i, j = int(x[1:]), int(y[1:])
                out += ['r%d' % k for k in range(i, j + 1)]
            except ValueError:
                out.append(r)
        elif r:
            out.append(r)
    return out


POOL = bytearray(0x2000000 >> 1)    # halfword bitmap (1 byte each, 16 MB): literal-pool / data targets
LIT = re.compile(r'\[pc, #(-?\d+)\]')


IRAMPOOL = set()
CODE_ORPHAN_OK = ((0xA0090000, 0xA00A4000), (0xA07FC000, 0xA07FE600), (0xA0A90000, 0xA0A98000))


def mark_pool(t, n=4):
    if t < 0x10000:
        IRAMPOOL.update(range(t & ~3, t + n, 4))
    for k in range(0, n, 2):
        x = (t + k - BASE) >> 1
        if 0 <= x < len(POOL):
            POOL[x] = 1


def sweep(mode, start, stop, path=FLASH, vma=BASE, funcs=None, tag=None):
    """yield (addr, raw, mnem, ops, func_start) for insns in functions of `mode`"""
    args = ['arm-none-eabi-objdump', '-D', '-b', 'binary', '-marm', '-m', 'armv5te']
    if mode:
        args += ['-M', 'force-thumb']
    args += ['--adjust-vma=0x%x' % vma, '--start-address=0x%x' % start, '--stop-address=0x%x' % stop, path]
    p = subprocess.Popen(args, stdout=subprocess.PIPE, text=True, bufsize=1 << 20)
    fl = funcs if funcs is not None else FUNCS[mode]
    starts = [s for s, _ in fl]
    cur = None
    for l in p.stdout:
        parts = l.rstrip('\n').split('\t')
        if len(parts) < 3 or not parts[0].endswith(':'):
            continue
        try:
            a = int(parts[0][:-1], 16)
        except ValueError:
            continue
        if cur is None or not (cur[0] <= a < cur[1]):
            j = bisect.bisect_right(starts, a) - 1
            cur = None
            # functions may nest/overlap: take the nearest of the last 3 starts whose body covers a
            for i in range(j, max(j - 3, -1), -1):
                if fl[i][0] <= a < fl[i][1]:
                    cur = fl[i]
                    break
            if cur is None:
                continue
        raw = parts[1].strip()
        mn = parts[2].strip()
        ops = ' '.join(x.strip() for x in parts[3:]).strip()
        if mn.startswith('ldr') or mn.startswith('vldr') or mn.startswith('add') and ', pc,' in ops:
            m = re.search(r'[@;]\s*\(?0x([0-9a-f]+)', l)
            if m and ('[pc' in ops):
                t = int(m.group(1), 16)
                mark_pool(t, 8 if mn.startswith('ldrd') else 4)
        yield a, raw, mn, ops, cur[0]


ALLSTARTS = sorted([s for s, _ in FUNCS[0]] + [s for s, _ in FUNCS[1]])


def PREV(a):
    i = bisect.bisect_right(ALLSTARTS, a) - 1
    return ALLSTARTS[i] if i >= 0 else 0


def main():
    sites = []
    stats = collections.Counter()
    thumb_lone_bl = []
    for mode in (0, 1):
        fl = FUNCS[mode]
        lo, hi = fl[0][0], max(e for _, e in fl)
        n = 0
        for a, raw, mn, ops, fs in sweep(mode, lo, hi):
            n += 1
            if mode == 1:
                hw = raw.split()
                if len(hw) == 2:
                    h1, h2 = int(hw[0], 16), int(hw[1], 16)
                    if not (h1 >> 11 == 0x1E and h2 >> 11 in (0x1F, 0x1D)):
                        sites.append((a, mode, raw, mn + ' ' + ops, 'THUMB_NONV5_PAIR|v5: two 16-bit halves (lone BL prefix/suffix or data); v7 decodes as Thumb-2 ' + mn, fs))
                        continue
                elif len(hw) == 1 and int(hw[0], 16) >> 11 in (0x1D, 0x1E, 0x1F):
                    sites.append((a, mode, raw, mn + ' ' + ops, 'THUMB_LONE_BL_HALF|' + mn, fs))
                    continue
            c = classify(mn, ops, raw, mode, a)
            if c:
                sites.append((a, mode, raw, mn + ' ' + ops, c[0] + '|' + c[1], fs))
        stats['insns_mode%d' % mode] = n
        print('mode', mode, 'insns in functions', n, file=sys.stderr)
    # ARM code outside every functions.tsv body (Ghidra missed it: Jazelle/Java VM glue, Nucleus asm glue).
    # Only dangerous classes, only AL-condition words whose +-3 neighbours are mostly AL-condition too.
    allf = sorted(FUNCS[0] + FUNCS[1])
    gaps, last = [], 0xA0060000
    for s0, e0 in allf:
        if s0 > last:
            gaps.append(((last + 3) & ~3, s0 & ~3))
        last = max(last, e0)
    gaps = [(x, y) for x, y in gaps if y > x]
    with open(FLASH, 'rb') as f:
        img = f.read(0x1400000)
    KEEP = ('MRS', 'MSR_CPSR_ctl', 'MSR_SPSR', 'CP14', 'CP15', 'SVC', 'BXJ', 'SWP', 'BKPT', 'LDM_EXC', 'LDM_STM_USER', 'DP_S_PC')
    norph = 0
    for a, raw, mn, ops, fs in sweep(0, 0xA0060000, last, funcs=gaps):
        if raw[:1] != 'e' or len(raw) != 8:
            continue
        c = classify(mn, ops, raw, 0, a)
        if not c or not c[0].startswith(KEEP):
            continue
        o = a - BASE
        ctx = sum(1 for k in (-12, -8, -4, 4, 8, 12) if 0 <= o + k < len(img) and img[o + k + 3] >> 4 == 0xE)
        if ctx < 4:
            continue
        sites.append((a, 0, raw, mn + ' ' + ops, c[0] + '|' + c[1], 'ORPHAN'))
        norph += 1
    del img
    print('orphan ARM sites', norph, 'in', len(gaps), 'gaps', file=sys.stderr)
    # internal-SRAM code (not in functions.tsv)
    for src, dst, ln in ((0xA12DD5B8, 0x0, 0xC70), (0xA12DE228, 0x1400, 0x43C)):
        fl = [(dst, dst + ln)]
        tmp = os.path.join(os.path.dirname(OUT), 'scratch', 'iram%x.bin' % dst)
        with open(FLASH, 'rb') as f:
            f.seek(src - BASE)
            open(tmp, 'wb').write(f.read(ln))
        for a, raw, mn, ops, fs in sweep(0, dst, dst + ln, path=tmp, vma=dst, funcs=fl):
            c = classify(mn, ops, raw, 0, a)
            if c:
                sites.append((a, 0, raw, mn + ' ' + ops, c[0] + '|' + c[1], 'IRAM%X' % dst))
    out = open(os.path.join(OUT, 'B-insn-sites.tsv'), 'w')
    out.write('# addr\tmode\tinsn\tcategory\tdetail\tfunc\tfunc_name\tran_in_emu\tkernel\tflags\n')
    cnt = collections.Counter()
    dropped = collections.Counter()
    for a, mode, raw, txt, cd, fs in sorted(sites, key=lambda s: (str(s[5]).startswith('IRAM') is False, s[0])):
        cat, det = (cd.split('|', 1) + [''])[:2]
        isiram = isinstance(fs, str) and fs.startswith('IRAM')
        isorph = fs == 'ORPHAN'
        flags = []
        if isiram and a in IRAMPOOL:
            dropped[cat] += 1
            continue
        if cat == 'BXJ':
            txt = 'bxj ' + det
        if isorph:
            fs = PREV(a)
            flags.append('orphan(no Ghidra function; after %08X)' % fs)
            if not any(x <= a < y for x, y in CODE_ORPHAN_OK) and not (
                    cat == 'SVC' and det in ('0x00000000', '0x00000002', '0x00000003', '0x00000004')):
                flags.append('likely-data')
        if isiram and raw[:1] != 'e' and cat != 'SVC':
            flags.append('cond')
            if cat not in ('MRS_CPSR', 'MRS_SPSR', 'MSR_CPSR_ctl', 'MSR_SPSR'):
                flags.append('likely-data')
        if not isiram:
            x = (a - BASE) >> 1
            if POOL[x] or (mode == 0 and POOL[x + 1]):
                dropped[cat] += 1
                continue
            if mode == 0 and raw[:1] != 'e' and cat not in ('LDRD_STRD',):
                flags.append('cond')
        fname = fs if isiram else NAMES.get(fs, 'fun_%08x' % fs)
        fa = fs if isiram else '%08X' % (fs | mode)
        ran = '-' if isiram else ('?' if isorph else ('1' if fs in RAN else '0'))
        ker = '1' if (not isiram and KERNEL[0] <= fs < KERNEL[1]) or isiram else '0'
        if ('cond' in flags and cat in ('LDM_STM_USERBANK', 'ALU_WRITE_PC_REG')) or (isiram and 'UNDEF' in txt):
            if 'likely-data' not in flags:
                flags.append('likely-data')
        if cat == 'SVC' and mode == 0 and det not in ('0x00000000', '0x00000002', '0x00000003', '0x00000004',
                                                       '0x009f0001', '0x009f0002', '0x00123456') and 'likely-data' not in flags:
            flags.append('likely-data')
        if cat in ('UNDEF', 'THUMB_NONV5_PAIR') or (cat.startswith('CP') and not cat.startswith('CP15') and not cat.startswith('CP14')) \
                or (isiram and cat.startswith('CP0')):
            flags.append('likely-data')
        out.write('%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\n' % (
            ('%08X' % a) if not isiram else ('%08X' % a), 'THUMB' if mode else 'ARM', txt.replace('\t', ' '), cat,
            det.replace('\t', ' '), fa, fname, ran, ker, ','.join(flags)))
        cnt[cat + (' (orphan)' if isorph else '') + (' (likely-data)' if 'likely-data' in flags else '')] += 1
    out.close()
    for k, v in sorted(cnt.items()):
        print('%-28s %6d' % (k, v))
    print('dropped as literal-pool data:', dict(dropped))
    print(dict(stats))


main()
