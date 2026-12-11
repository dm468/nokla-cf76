#!/usr/bin/env python3
"""mkimage.py - build el71-native.bin + patches.bin from the base full flash (el71-native DESIGN 3.4, task M1-T1).

Input
  --base   fwsrc/emu/el71-emu.bin  (user's full flash + emu l1bbc patches; contains the user's IMEI/ESN: never publish)
  --stock  flashes/EL71v45.bin     (stock sw45; used to tell the user's own patches apart from Siemens code)
  --sites  research/B-insn-sites.tsv (census of privileged/SVC sites, made on the stock image; `likely-data` skipped)
  --hle    patches/hle.tsv         (HLE entries: ARM/THUMB function entries, veneer literals, bx-lr stubs)
  --alias  patches/mmio-alias.tsv  (M2-T2: literal pointers into DSP/TPU RAM -> plain-memory aliases 0x0F1x0000;
                                    made by tools/alias-scan.py; '' = none)
Output (default build/)
  el71-native.bin   patched 64 MB image (written by copy + in-place mmap edits, never read whole into RAM)
  patches.bin       compact edit list + trap-site table + HLE table (format below), for `el71img apply` on the phone
                    and for the runner (SIGILL site lookup)
  el71-native.sites.tsv  same trap-site table as text
  mkimage-report.txt     counts per category, skipped sites, user-patch scan, verification

Edits (DESIGN 3.4)
  svc 0 (NU_SUPERVISOR_MODE)          -> ARM E1A00000 / THUMB 46C0 (nop)
  every other svc                     -> udf (SIGILL); the runner looks the site up in the trap-site table
  inline mrs/msr CPSR (control), mrs/msr SPSR, ldm {..pc}^, movs pc, mcr/mrc p14/p15 -> ARM udf (tagged)
  msr CPSR_f (flags only), bxj, add pc,pc,rX table jumps, mov pc,rX     -> left alone (work in USR on ARMv7)
  literal words from mmio-alias.tsv   -> new value (kind 20 MMIO_ALIAS; old value checked)
  HLE entries from hle.tsv: A = E51FF004 + .word 0x0F000000+8*slot; T = bx pc; nop (+nop) + the same ARM pair;
                            LIT = literal := slot address; RET = E12FFF1E
  Sites whose bytes in --base differ from --stock (overwritten by the user's own patches) are skipped and listed.
  Code added by the user's patches (bytes that differ from stock, outside the swilib table A0074000-A0077FFF and
  the EEPROM records A007F000-A0080FFF) is scanned heuristically for svc / privileged ARM; findings are patched
  the same way and flagged PATCHSCAN. In the user's full the SWI vector is patched (ITCM 0x2A4 -> A0078088):
  svc N >= 5 is a swilib call (table *(A8F6A490) or A0074000; bit 0x8000 = return the address; THUMB svc 0xC7 =
  16-bit number in the next halfword), so these udf sites are kind SVC_SWI.

UDF encodings
  ARM   E7F000F0 | (imm16 >> 4) << 8 | (imm16 & 15)
        imm16 = svc number for svc N < 0xF000 (N != 0x10; E7F001F0 is the Linux ptrace breakpoint -> SIGTRAP)
              = 0xF000 | kind otherwise (kind codes below)
  THUMB DE00 | imm8, imm8 = svc number (Thumb svc has 8 bits); svc 1 -> DE00 (DE01 is the ptrace breakpoint)
  The trap-site table is authoritative: the runner must always look the PC up there (imm is only a hint).

patches.bin (little-endian)
  header 128 bytes: char magic[8]="EL71PTCH"; u32 version=1; u32 image_size; u32 n_edits; u32 n_sites; u32 n_hle;
         u32 slot_base=0x0F000000; u8 sha256_base[32]; u8 sha256_out[32]; u8 pad[32]
  edits  n_edits x { u32 offset; u16 len; u16 kind; u8 old[len]; u8 new[len]; pad to 4 }   (offset = addr-A0000000)
  sites  n_sites x { u32 addr; u32 orig; u32 arg; u16 imm; u8 kind; u8 flags }               sorted by addr
         orig = original instruction (ARM word or THUMB halfword); arg = svc number (THUMB 0xC7: the 16-bit number)
  hle    n_hle x { u32 addr; u16 slot (0xFFFF none); u8 mode (0 A, 1 T, 2 LIT, 3 RET); u8 reserved; char stub[24] }
  kinds: 1 SVC_NOP 2 SVC_SEXIT(2,3) 3 SVC_4 4 SVC_SWI(other numbers) 5 MRS_CPSR 6 MSR_CPSR 7 EXC(spsr, ldm^, movs pc)
         8 CP(p14/p15) 16 HLE_A 17 HLE_T 18 HLE_LIT 19 HLE_RET 20 MMIO_ALIAS
  flags: 1 THUMB, 2 COND (ARM cond != AL: runner must evaluate cond and skip if false), 4 EXT (THUMB svc 0xC7, 4 bytes),
         8 PATCHSCAN (found in the user's patch code), 16 DEAD (inside the body of an HLE'd function)

usage: mkimage.py [--out-dir build] [--rescan] [...]; --rescan re-runs research/B-scan.py on the output (~25 s)
"""
import argparse, bisect, hashlib, mmap, os, re, shutil, struct, subprocess, sys, time, collections

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
B = os.path.dirname(ROOT)
# release tree: firmware function table + base image in src/fw/ (the development tree had them in ../fwsrc)
FW = os.path.join(ROOT, 'fw') if os.path.isdir(os.path.join(ROOT, 'fw')) else os.path.join(B, 'fwsrc', 'fw')
BASE = 0xA0000000
SIZE = 0x4000000
SLOT_BASE = 0x0F000000
IRAM_MAP = ((0x0000, 0x0C70, 0xA12DD5B8), (0x1400, 0x183C, 0xA12DE228))   # ITCM addr range -> flash copy

K_SVC_NOP, K_SVC_SEXIT, K_SVC_4, K_SVC_SWI, K_MRS, K_MSR, K_EXC, K_CP = 1, 2, 3, 4, 5, 6, 7, 8
K_HLE = {'A': 16, 'T': 17, 'LIT': 18, 'RET': 19}
K_ALIAS = 20
K_VKP = 21
KNAME = {1: 'SVC_NOP', 2: 'SVC_SEXIT', 3: 'SVC_4', 4: 'SVC_SWI', 5: 'MRS_CPSR', 6: 'MSR_CPSR', 7: 'EXC', 8: 'CP',
         16: 'HLE_A', 17: 'HLE_T', 18: 'HLE_LIT', 19: 'HLE_RET', 20: 'MMIO_ALIAS', 21: 'VKP'}
F_THUMB, F_COND, F_EXT, F_PATCHSCAN, F_DEAD = 1, 2, 4, 8, 16
CAT_KIND = {'MRS_CPSR': K_MRS, 'MSR_CPSR_ctl': K_MSR, 'MRS_SPSR': K_EXC, 'MSR_SPSR': K_EXC,
            'LDM_EXC_RETURN': K_EXC, 'DP_S_PC_EXC_RETURN': K_EXC, 'LDM_STM_USERBANK': K_EXC}
LEAVE = {'MSR_CPSR_flags', 'BXJ', 'ALU_PC_JUMPTABLE', 'ALU_WRITE_PC_REG', 'UNDEF'}
ARM_NOP, THUMB_NOP, ARM_BXLR, ARM_LDRPC = 0xE1A00000, 0x46C0, 0xE12FFF1E, 0xE51FF004
USER_SKIP = ((0xA0074000, 0xA0078000, 'swilib table'), (0xA007F000, 0xA0081000, 'EEPROM records / boot info'))
SCAN_ZONE = (0xA0060000, 0xA1600000)


def arm_udf(imm16):
    return 0xE7F000F0 | ((imm16 >> 4) & 0xFFF) << 8 | (imm16 & 15)


def thumb_udf(imm8):
    return 0xDE00 | (imm8 & 0xFF)


def vkp_data(s):
    """VKP data field: hex bytes, or comma-separated hex bytes / 0xXXXXXXXX words (little-endian), as siepatcher"""
    out = b''
    for p in s.split(','):
        out += int(p, 16).to_bytes(4, 'little') if p[:2].lower() == '0x' else bytes.fromhex(p)
    return out


def iram_to_flash(a):
    for lo, hi, fl in IRAM_MAP:
        if lo <= a < hi:
            return fl + a - lo
    return None


class Img:
    def __init__(self, path, write=False):
        self.f = open(path, 'r+b' if write else 'rb')
        self.m = mmap.mmap(self.f.fileno(), 0, access=mmap.ACCESS_WRITE if write else mmap.ACCESS_READ)
        assert len(self.m) == SIZE, '%s: size %d != 64 MB' % (path, len(self.m))

    def w32(self, a):
        return struct.unpack_from('<I', self.m, a - BASE)[0]

    def w16(self, a):
        return struct.unpack_from('<H', self.m, a - BASE)[0]

    def get(self, a, n):
        return bytes(self.m[a - BASE:a - BASE + n])

    def put(self, a, data):
        self.m[a - BASE:a - BASE + len(data)] = data

    def chunk(self, off, n):
        """bulk read through the fd (keeps the mmap sparse: RSS stays small)"""
        return os.pread(self.f.fileno(), n, off)

    def sha256(self):
        h = hashlib.sha256()
        for off in range(0, SIZE, 1 << 20):
            h.update(self.chunk(off, 1 << 20))
        return h.digest()


class Builder:
    def __init__(self, args):
        self.a = args
        self.log = []
        self.cnt = collections.Counter()
        self.sites = {}          # addr -> (orig, arg, imm, kind, flags, src)
        self.edits = {}          # addr -> (old bytes, new bytes, kind)
        self.edited = set()      # every byte address touched
        self.covered = []        # (lo, hi, name) bytes owned by HLE entries
        self.bodies = []         # (lo, hi, name) HLE'd function bodies (dead code)
        self.hle = []            # (addr, slot, mode, stub)
        self.skipped = []        # (addr, why)

    def p(self, *x):
        s = ' '.join(str(i) for i in x)
        self.log.append(s)
        print(s)

    # ------------------------------------------------------------------ edits
    def edit(self, a, new, kind):
        old = self.base.get(a, len(new))
        for k in range(len(new)):
            if self.owner(a + k):
                raise SystemExit('edit %08X overlaps HLE entry %s' % (a, self.owner(a + k)))
        for k in range(len(new)):
            if a + k in self.edited:
                raise SystemExit('edit %08X overlaps an earlier edit at %08X' % (a, a + k))
        self.edited.update(range(a, a + len(new)))
        self.edits[a] = (old, new, kind)
        self.out.put(a, new)

    def owner(self, a):
        for lo, hi, n in self.covered:
            if lo <= a < hi:
                return n
        return None

    def in_body(self, a):
        i = bisect.bisect_right(self._bstarts, a) - 1
        if i >= 0 and self.bodies[i][0] <= a < self.bodies[i][1]:
            return self.bodies[i][2]
        return None

    def user_changed(self, a, n):
        return self.base.get(a, n) != self.stock.get(a, n)

    # ------------------------------------------------------------------ HLE
    def load_hle(self):
        funcs = {}
        for l in open(FW + '/functions.tsv', encoding='utf-8'):
            if l.startswith('#'):
                continue
            f = l.split('\t')
            if f[2].isdigit() and int(f[2]) > 1:
                funcs[int(f[0], 16) & ~1] = int(f[2])
        slots = {}
        for ln, l in enumerate(open(self.a.hle, encoding='utf-8'), 1):
            if l.startswith('#') or not l.strip():
                continue
            f = l.rstrip('\n').split('\t')
            if len(f) < 6:
                raise SystemExit('hle.tsv:%d: need >= 6 columns' % ln)
            addr, mode, slot, stub, args, expect = int(f[0], 16), f[1], f[2], f[3], f[4], f[5]
            slot = None if slot == '-' else int(slot)
            if mode not in K_HLE:
                raise SystemExit('hle.tsv:%d: bad mode %s' % (ln, mode))
            if slot is not None:
                if not 0 < slot < 512:
                    raise SystemExit('hle.tsv:%d: slot %d out of range' % (ln, slot))
                if slots.setdefault(slot, stub) != stub:
                    raise SystemExit('hle.tsv:%d: slot %d used by %s and %s' % (ln, slot, slots[slot], stub))
            elif mode != 'RET':
                raise SystemExit('hle.tsv:%d: mode %s needs a slot' % (ln, mode))
            # the swilib table (A0074000-A0077FFF) is the user's library: a LIT row there is checked by `expect`
            if self.user_changed(addr & ~1, 8) and not (mode == 'LIT' and 0xA0074000 <= addr < 0xA0078000):
                raise SystemExit('hle.tsv:%d: %08X was changed by the user\'s patches (base != stock)' % (ln, addr))
            cur = self.base.w32(addr & ~3) if mode != 'T' else self.base.w16(addr & ~1)
            if expect != '-' and cur != int(expect, 16):
                raise SystemExit('hle.tsv:%d: %08X expected %s, image has %08x' % (ln, addr, expect, cur))
            sa = SLOT_BASE + 8 * slot if slot is not None else 0
            if mode == 'A':
                assert addr % 4 == 0
                new = struct.pack('<II', ARM_LDRPC, sa)
                body = funcs.get(addr, 8)
            elif mode == 'T':
                a0 = addr & ~1
                if a0 % 4 == 0:     # bx pc; nop; [ARM] ldr pc,[pc,#-4]; .word
                    new = struct.pack('<HHII', 0x4778, THUMB_NOP, ARM_LDRPC, sa)
                else:               # nop; bx pc; nop; [ARM at a0+6] ...
                    new = struct.pack('<HHHII', THUMB_NOP, 0x4778, THUMB_NOP, ARM_LDRPC, sa)
                addr = a0
                body = max(funcs.get(a0, len(new)), len(new))
                if funcs.get(a0) and funcs[a0] < len(new):
                    raise SystemExit('hle.tsv:%d: THUMB function %08X is %d bytes, entry needs %d' %
                                     (ln, a0, funcs[a0], len(new)))
            elif mode == 'LIT':
                assert addr % 4 == 0
                new = struct.pack('<I', sa)
                body = 4
            else:
                new = struct.pack('<I', ARM_BXLR)
                body = funcs.get(addr, 4)
            self.edit(addr, new, K_HLE[mode])
            self.covered.append((addr, addr + len(new), stub))
            if mode in ('A', 'T', 'RET'):
                self.bodies.append((addr, addr + max(body, len(new)), stub))
            self.hle.append((addr, slot, mode, stub))
            self.cnt['hle_' + mode] += 1
        self.bodies.sort()
        # a function body must not swallow a later HLE entry (nested Ghidra functions): clip
        for i in range(len(self.bodies) - 1):
            lo, hi, n = self.bodies[i]
            if hi > self.bodies[i + 1][0]:
                self.bodies[i] = (lo, self.bodies[i + 1][0], n)
        self._bstarts = [b[0] for b in self.bodies]
        self.cnt['hle_slots'] = len(slots)

    # ------------------------------------------------------------------ VKP patches (internet task: netfw)
    def load_vkp(self):
        """patches/vkp.list: one VKP path per line (relative to el71-native/), applied last as kind 21 VKP edits.
        Per record: base already == new -> skipped (the user's image has it); base == old (or FF with
        old_equal_ff) -> applied; anything else -> error. The code must not contain svc/privileged insns (not scanned)."""
        if not self.a.vkp or not os.path.exists(self.a.vkp):
            return
        for ln, l in enumerate(open(self.a.vkp, encoding='utf-8'), 1):
            l = l.split('#')[0].strip()
            if not l:
                continue
            path = os.path.join(ROOT, l)
            n_app = n_have = 0
            off, old_ff = 0, False
            pend, recs = {}, []  # addr -> new byte; a later record may rewrite an earlier one (SDHC "Real size")
            for raw in open(path, encoding='cp1251', errors='ignore'):
                t = raw.split(';')[0].split('//')[0].strip()
                if not t or t.startswith('/*') or t.startswith('*'):
                    continue
                if t.startswith('#pragma'):
                    if 'old_equal_ff' in t:
                        old_ff = 'enable' in t
                    continue
                m = re.match(r'^\+(?:0x)?([0-9A-Fa-f]+)$', t)
                if m:
                    off = int(m[1], 16)
                    continue
                m = re.match(r'^(?:0x)?([0-9A-Fa-f]+):\s*([0-9A-Fa-fx,]+)(?:\s+([0-9A-Fa-fx,]+))?\s*$', t)
                if not m:
                    continue
                a = int(m[1], 16) + off
                if a < BASE:
                    a += BASE
                old, new = (vkp_data(m[2]), vkp_data(m[3])) if m[3] else (None, vkp_data(m[2]))
                if old is None and old_ff:
                    old = b'\xff' * len(new)
                recs.append((a, old, new))
            for a, old, new in recs:
                for k, b in enumerate(new):
                    pend[a + k] = b
            fin, pend = pend, {}
            for a, old, new in recs:
                base = self.base.get(a, len(new))
                cur = bytes(pend.get(a + k, b) for k, b in enumerate(base))
                done = base == bytes(fin[a + k] for k in range(len(new)))   # the base has the VKP's end state
                if cur != new and old is not None and cur != old and not done:
                    raise SystemExit('vkp %s: %08X image has %s, VKP expects old %s' % (l, a, cur.hex(), old.hex()))
                for k, b in enumerate(new):
                    pend[a + k] = b
            seen = set()        # per record (as before), with the VKP's end state; a rewritten byte goes once
            for a, old, new in recs:
                seg = [x for x in range(a, a + len(new)) if x not in seen]
                seen.update(seg)
                while seg:
                    k = 1
                    while k < len(seg) and seg[k] == seg[0] + k:
                        k += 1
                    lo, data = seg[0], bytes(fin[x] for x in seg[:k])
                    seg = seg[k:]
                    if self.base.get(lo, len(data)) == data:
                        n_have += len(data)
                    else:
                        self.edit(lo, data, K_VKP)
                        n_app += len(data)
            self.cnt['vkp_bytes'] += n_app
            self.p('vkp %s: %d bytes applied, %d bytes already in the base' % (l, n_app, n_have))

    # ------------------------------------------------------------------ MMIO RAM aliases (M2-T2)
    def load_alias(self):
        if not self.a.alias:
            return
        for ln, l in enumerate(open(self.a.alias, encoding='utf-8'), 1):
            if l.startswith('#') or not l.strip():
                continue
            f = l.rstrip('\n').split('\t')
            addr, old, new = int(f[0], 16), int(f[1], 16), int(f[2], 16)
            if addr % 4 or self.base.w32(addr) != old:
                raise SystemExit('mmio-alias.tsv:%d: %08X expected %08X, image has %08x' % (ln, addr, old, self.base.w32(addr)))
            self.edit(addr, struct.pack('<I', new), K_ALIAS)
            self.cnt['mmio_alias'] += 1

    # ------------------------------------------------------------------ census sites
    def add_site(self, a, thumb, orig, kind, arg=0, flags=0, src='tsv', ext=None):
        if self.owner(a):
            self.cnt['covered_by_hle'] += 1
            return
        if self.in_body(a):
            flags |= F_DEAD
        if thumb:
            flags |= F_THUMB
            if kind == K_SVC_NOP:
                new, imm = struct.pack('<H', THUMB_NOP), 0
            else:
                imm = arg if (kind in (K_SVC_SEXIT, K_SVC_4, K_SVC_SWI) and arg not in (0, 1) and arg < 256) else 0
                if ext is not None:
                    flags |= F_EXT
                    arg = ext
                new = struct.pack('<H', thumb_udf(imm))
        else:
            if (orig >> 28) != 0xE:
                flags |= F_COND
            if kind == K_SVC_NOP:
                new, imm = struct.pack('<I', ARM_NOP), 0
            else:
                if kind in (K_SVC_SEXIT, K_SVC_4, K_SVC_SWI) and arg < 0xF000 and arg != 0x10:
                    imm = arg
                else:
                    imm = 0xF000 | kind
                new = struct.pack('<I', arm_udf(imm))
        self.edit(a, new, kind)
        if kind != K_SVC_NOP:
            self.sites[a] = (orig, arg, imm, kind, flags, src)
        self.cnt['%s%s%s' % (KNAME[kind], '_T' if thumb else '_A', '_dead' if flags & F_DEAD else '')] += 1

    def svc_kind(self, n):
        return K_SVC_NOP if n == 0 else K_SVC_SEXIT if n in (2, 3) else K_SVC_4 if n == 4 else K_SVC_SWI

    def load_sites(self):
        n = 0
        seen = set()
        for l in open(self.a.sites, encoding='utf-8'):
            if l.startswith('#'):
                continue
            f = l.rstrip('\n').split('\t')
            if 'likely-data' in f[9]:
                continue
            cat = f[3]
            if cat in LEAVE:
                self.cnt['leave_' + cat] += 1
                continue
            n += 1
            a = int(f[0], 16)
            thumb = f[1] == 'THUMB'
            if a < 0x10000:
                fa = iram_to_flash(a)
                if fa is None:
                    self.skipped.append((a, 'IRAM address outside the copied images'))
                    continue
                a = fa
            if a in seen:
                self.cnt['tsv_duplicate_after_iram_map'] += 1
                continue
            seen.add(a)
            w = 2 if thumb else 4
            if self.user_changed(a, w) and 'user-site' not in f[9]:   # 'user-site': row describes the base (M1-T5)
                self.skipped.append((a, 'bytes changed by the user\'s patches: stock %s, base %s (%s)' % (
                    self.stock.get(a, w)[::-1].hex(), self.base.get(a, w)[::-1].hex(), f[2])))
                self.cnt['skip_user_changed'] += 1
                continue
            orig = self.base.w16(a) if thumb else self.base.w32(a)
            if cat == 'SVC':
                if thumb:
                    if orig & 0xFF00 != 0xDF00:
                        raise SystemExit('%08X: TSV says THUMB svc, image has %04x' % (a, orig))
                    num = orig & 0xFF
                else:
                    if orig & 0x0F000000 != 0x0F000000:
                        raise SystemExit('%08X: TSV says ARM svc, image has %08x' % (a, orig))
                    num = orig & 0xFFFFFF
                self.add_site(a, thumb, orig, self.svc_kind(num), num)
            elif cat in CAT_KIND or cat.startswith('CP15_') or cat.startswith('CP14_'):
                if thumb:
                    raise SystemExit('%08X: THUMB %s?' % (a, cat))
                kind = CAT_KIND.get(cat, K_CP)
                self.add_site(a, False, orig, kind, 0)
            else:
                self.skipped.append((a, 'unhandled category %s: %s' % (cat, f[2])))
                self.cnt['skip_unhandled_' + cat] += 1
        self.cnt['tsv_sites_considered'] = n

    # ------------------------------------------------------------------ user patch code scan
    def objdump(self, lo, hi, thumb):
        args = ['arm-none-eabi-objdump', '-D', '-b', 'binary', '-marm', '-m', 'armv5te']
        if thumb:
            args += ['-M', 'force-thumb']
        args += ['--adjust-vma=0x%x' % BASE, '--start-address=0x%x' % lo, '--stop-address=0x%x' % hi, self.a.base]
        out = {}
        for l in subprocess.run(args, capture_output=True, text=True).stdout.splitlines():
            p = l.split('\t')
            if len(p) >= 3 and p[0].strip().endswith(':'):
                try:
                    out[int(p[0].strip()[:-1], 16)] = (p[1].strip(), p[2].strip(), p[3].strip() if len(p) > 3 else '')
                except ValueError:
                    pass
        return out

    def user_ranges(self):
        rs = []
        lo, hi = SCAN_ZONE
        CH = 4096
        for off in range(lo - BASE, hi - BASE, CH):
            bb, ss = self.base.chunk(off, CH), self.stock.chunk(off, CH)
            if bb == ss:
                continue
            for k in range(CH):
                if bb[k] != ss[k]:
                    a = BASE + off + k
                    if any(x <= a < y for x, y, _ in USER_SKIP):
                        continue
                    if rs and a - rs[-1][1] < 16:
                        rs[-1][1] = a + 1
                    else:
                        rs.append([a, a + 1])
        return rs

    def heuristic_scan(self, rs):
        """report-only cross-check of descend(): svc / privileged words that merely look like code"""
        found = []
        for lo, hi in rs:
            plo, phi = (lo - 16) & ~3, (hi + 19) & ~3
            arm = self.objdump(plo, phi, False)
            thm = self.objdump(plo, phi, True)

            def armish(a):
                return sum(1 for d in (-8, -4, 4, 8) if (self.base.w32(a + d) >> 28) == 0xE)

            for a in range(lo & ~3, hi, 4):
                w = self.base.w32(a)
                if (w >> 28) != 0xE or armish(a) < 2:
                    continue
                d = arm.get(a)
                mn = d[1] if d else ''
                if (w & 0x0F000000) == 0x0F000000:
                    num = w & 0xFFFFFF
                    if num < 0x10000:
                        found.append((a, False, w, self.svc_kind(num), num, None, 'svc 0x%x' % num))
                elif re.match(r'mrs\b', mn) and 'CPSR' in d[2]:
                    found.append((a, False, w, K_MRS, 0, None, mn + ' ' + d[2]))
                elif re.match(r'mrs\b', mn) or (re.match(r'msr\b', mn) and d[2].startswith('SPSR')):
                    found.append((a, False, w, K_EXC, 0, None, mn + ' ' + d[2]))
                elif re.match(r'msr\b', mn):
                    fld = d[2].split(',')[0]
                    f2 = fld.split('_')[1] if '_' in fld else 'fc'
                    if not (set(f2) <= set('fg') or fld.startswith('APSR')):
                        found.append((a, False, w, K_MSR, 0, None, mn + ' ' + d[2]))
                elif re.match(r'(mcr|mrc)\b', mn) and re.match(r'(p?14|p?15),', d[2]):
                    found.append((a, False, w, K_CP, 0, None, mn + ' ' + d[2]))
                elif re.match(r'ldm', mn) and d[2].endswith('^'):
                    found.append((a, False, w, K_EXC, 0, None, mn + ' ' + d[2]))
            for a in range(lo & ~1, hi, 2):
                h = self.base.w16(a)
                if h & 0xFF00 != 0xDF00:
                    continue
                if armish(a & ~3) >= 3 and (self.base.w32(a & ~3) >> 28) == 0xE:
                    continue        # inside ARM code
                win = [thm.get(a + d) for d in range(-8, 10, 2)]
                if any(x is None or 'UNDEFINED' in x[2] or 'UNDEFINED' in x[1] or x[1].startswith('.')
                       for x in win):
                    continue
                prev = self.base.w16(a - 2)
                if 0xF000 <= prev < 0xF800:
                    continue
                num = h & 0xFF
                ext = self.base.w16(a + 2) if num == 0xC7 else None
                found.append((a, True, h, self.svc_kind(num), num, ext, 'svc 0x%x%s' % (
                    num, ' ext 0x%x' % ext if ext is not None else '')))
        return found

    # recursive descent over the user's patch code -------------------------------------------------
    def descend(self, rs):
        """Follow control flow from known entries through the bytes the user's patches changed.
        Returns (insns {addr: thumb}, data set of literal addresses, seeds)."""
        rs = [(lo & ~3, (hi + 3) & ~3) for lo, hi in rs]
        starts = [r[0] for r in rs]

        def inr(a):
            i = bisect.bisect_right(starts, a) - 1
            return i >= 0 and rs[i][0] <= a < rs[i][1]

        def free_area(lo, hi):
            return all(b == 0xFF for b in self.stock.chunk(lo - BASE, hi - lo))
        area = [(lo, hi) for lo, hi in rs if free_area(lo, hi)]
        astarts = [r[0] for r in area]

        def in_area(a):
            i = bisect.bisect_right(astarts, a) - 1
            return i >= 0 and area[i][0] <= a < area[i][1]

        def sx(v, bits):
            return v - (1 << bits) if v & (1 << (bits - 1)) else v

        seeds = []
        # 1. swilib table entries (A0074000, 0x1000 words) that point into patch code
        for i in range(0x1000):
            v = self.base.w32(0xA0074000 + 4 * i)
            if in_area(v & ~1):
                seeds.append((v & ~1, bool(v & 1), 'swilib 0x%x' % i))
        # 2. functions.tsv entries of the user's patch functions
        for l in open(FW + '/functions.tsv', encoding='utf-8'):
            if l.startswith('#'):
                continue
            f = l.split('\t')
            v = int(f[0], 16)
            if in_area(v & ~1):
                seeds.append((v & ~1, bool(v & 1), 'functions.tsv %s' % f[1]))
        # 3. hooks: changed words in modified Siemens code that point into patch code (literals),
        #    and Thumb BL / ARM BL,B in modified Siemens code that land there
        for lo, hi in rs:
            if (lo, hi) in area:
                continue
            for a in range(lo, hi, 4):
                v = self.base.w32(a)
                if in_area(v & ~1) and (v & 1 or (self.base.w32(v & ~3) >> 28) == 0xE):
                    seeds.append((v & ~1, bool(v & 1), 'pointer @%08X' % a))
                if (v >> 24) & 0x0E == 0x0A and (v >> 28) != 0xF:
                    t = a + 8 + (sx(v & 0xFFFFFF, 24) << 2)
                    if in_area(t):
                        seeds.append((t, False, 'ARM b/bl @%08X' % a))
            for a in range(lo, hi, 2):
                h, n = self.base.w16(a), self.base.w16(a + 2)
                if 0xF000 <= h < 0xF800 and (n >= 0xF800 or 0xE800 <= n < 0xF000):
                    t = a + 4 + (sx(((h & 0x7FF) << 12) | ((n & 0x7FF) << 1), 23))
                    thumb = n >= 0xF800
                    if not thumb:
                        t &= ~3
                    if in_area(t):
                        seeds.append((t, thumb, 'THUMB bl @%08X' % a))
        seen_seeds = set((a, t) for a, t, _ in seeds)
        while True:
            insns, data = self._walk(seeds, inr, sx)
            # more entries: literals of reached code and pointer words in patch data that point at a prologue
            more = []
            cands = [(la, 'literal') for la in data if la % 4 == 0 and inr(la)]
            for lo, hi in area:
                cands += [(x, 'pointer') for x in range(lo, hi, 4) if x not in insns]
            for la, why in cands:
                v = self.base.w32(la)
                t, th = v & ~1, bool(v & 1)
                if not in_area(t) or (t, th) in seen_seeds or (t in insns):
                    continue
                if why == 'pointer' or not th:
                    if th and not (0xB400 <= self.base.w16(t) < 0xB600):
                        continue
                    if not th and (t & 3 or not ((self.base.w32(t) & 0xFFFF0000) == 0xE92D0000
                                                 or self.base.w32(t) == 0xE52DE004)):
                        continue
                seen_seeds.add((t, th))
                more.append((t, th, '%s @%08X' % (why, la)))
            if not more:
                break
            seeds += more
        return insns, data, seeds

    def _walk(self, seeds, inr, sx):
        insns, data = {}, set()
        work = list((a, t) for a, t, _ in seeds)
        while work:
            a, thumb = work.pop()
            while True:
                if not inr(a) or a in insns or a in data or (not thumb and a & 3):
                    break
                if thumb:
                    h = self.base.w16(a)
                    n = self.base.w16(a + 2)
                    if 0xF000 <= h < 0xF800:
                        if not (n >= 0xF800 or (0xE800 <= n < 0xF000 and not n & 1)):
                            break
                        t = a + 4 + sx(((h & 0x7FF) << 12) | ((n & 0x7FF) << 1), 23)
                        insns[a] = True
                        work.append((t, True) if n >= 0xF800 else (t & ~3, False))
                        a += 4
                        continue
                    if h >= 0xE800 or 0xDE00 <= h < 0xDF00 or 0xB100 <= h < 0xB400 or 0xB600 <= h < 0xBC00 \
                            or 0xBE00 <= h < 0xC000 or (0x4400 <= h < 0x4700 and not h & 0xC0) \
                            or (0x4700 <= h < 0x4800 and h & 7):
                        break                                   # not ARMv5T Thumb: data
                    insns[a] = True
                    if 0x4800 <= h < 0x5000:                    # ldr rX,[pc,#]
                        la = ((a + 4) & ~3) + (h & 0xFF) * 4
                        data.update((la, la + 2))
                    if 0xE000 <= h < 0xE800:                    # b
                        work.append((a + 4 + (sx(h & 0x7FF, 11) << 1), True))
                        break
                    if 0xD000 <= h < 0xDE00:                    # b<cond>
                        work.append((a + 4 + (sx(h & 0xFF, 8) << 1), True))
                    if 0x4700 <= h < 0x4780:                    # bx
                        if h == 0x4778:
                            work.append(((a + 4) & ~3, False))
                        break
                    if 0xBD00 <= h < 0xBE00:                    # pop {..,pc}
                        break
                    if 0x4400 <= h < 0x4700 and (h & 0x87) == 0x87 and (h >> 8) in (0x44, 0x46):
                        if h & 0xFF87 == 0x4487:                # add pc, rX: compiler switch table?
                            for t in self._thumb_switch(a, data):
                                work.append((t, True))
                        break                                   # add/mov pc, rX
                    if h == 0xDFC7:                             # swilib svc with the number in the next halfword
                        data.add(a + 2)
                        a += 4
                        continue
                    a += 2
                else:
                    w = self.base.w32(a)
                    c = w >> 28
                    insns[a] = False
                    if c == 0xF:
                        if (w >> 25) & 7 == 5:                  # blx imm
                            work.append((a + 8 + (sx(w & 0xFFFFFF, 24) << 2) + ((w >> 23) & 2), True))
                            a += 4
                            continue
                        del insns[a]
                        break
                    if (w >> 25) & 7 == 5:                      # b / bl
                        t = a + 8 + (sx(w & 0xFFFFFF, 24) << 2)
                        work.append((t, False))
                        if not (w >> 24) & 1 and c == 0xE:
                            break
                    elif (w & 0x0FFFFFD0) == 0x012FFF10:        # bx / blx reg
                        if not w & 0x20 and c == 0xE:
                            break
                    elif (w & 0x0F7F0000) == 0x051F0000:        # ldr rX,[pc,#+-imm]
                        off = w & 0xFFF
                        la = a + 8 + (off if w & (1 << 23) else -off)
                        data.add(la)
                        if (w >> 12) & 15 == 15:
                            t = self.base.w32(la) if BASE <= la < BASE + SIZE else 0
                            work.append((t & ~1, bool(t & 1)))
                            if c == 0xE:
                                break
                    elif (w & 0x0C10F000) == 0x0410F000 or (w & 0x0E108000) == 0x08108000:
                        if c == 0xE:                            # ldr pc / ldm {..pc}
                            break
                    elif (w & 0x0C00F000) == 0x0000F000 and (w & 0x0F900000) != 0x01000000:
                        if (w & 0x0FFFFFF0) & 0x0FFF0F80 == 0x008FF100 and c != 0xE:   # addcc pc,pc,rX,lsl#2
                            t = a + 4
                            while (self.base.w32(t + 4) >> 24) == 0xEA:
                                t += 4
                                work.append((t + 8 + (sx(self.base.w32(t) & 0xFFFFFF, 24) << 2), False))
                        if c == 0xE:
                            break                               # mov/add pc,...
                    a += 4
        for a in list(insns):
            if a in data:
                del insns[a]
        return insns, data

    def _thumb_switch(self, a, data):
        """adr rT,table; [lsls rI,rI,#1]; ldrh/ldrb rX,[rT,rI]; [lsls rX,rX,#1]; add pc,rX  (count from cmp rI,#N)"""
        rx = (self.base.w16(a) >> 3) & 15
        tab = elem = rt = ri = None
        scale = 1
        for k in range(1, 7):
            h = self.base.w16(a - 2 * k)
            if tab is None and elem is None and h & 0xFFC0 == 0x0040 and (h & 7) == rx and ((h >> 3) & 7) == rx:
                scale = 2                                       # lsls rX,rX,#1 after the load
            elif elem is None and h & 0xFE00 in (0x5A00, 0x5C00) and (h & 7) == rx:
                elem = 2 if h & 0xFE00 == 0x5A00 else 1
                rt, ri = (h >> 3) & 7, (h >> 6) & 7
            elif elem is not None and h & 0xF800 == 0xA000 and (h >> 8) & 7 == rt:
                tab = ((a - 2 * k + 4) & ~3) + (h & 0xFF) * 4
                break
        if tab is None:
            return []
        n = None
        for k in range(1, 16):
            h = self.base.w16(a - 2 * k)
            if h & 0xF800 == 0x2800 and (h >> 8) & 7 == ri:
                n = (h & 0xFF) + 1
                break
        if n is None:
            return []
        out = []
        for i in range(n):
            e = self.base.w16(tab + 2 * i) if elem == 2 else self.base.get(tab + i, 1)[0]
            out.append(a + 4 + e * scale)
            data.update(range(tab + (i * elem & ~1), tab + i * elem + elem, 2))
        return out

    def classify_arm(self, w):
        c = w >> 28
        if c == 0xF:
            return None
        if (w & 0x0F000000) == 0x0F000000:
            return 'svc'
        if (w & 0x0FBF0FFF) == 0x010F0000:
            return K_EXC if w & (1 << 22) else K_MRS
        if (w & 0x0FB0FFF0) == 0x0120F000 or (w & 0x0FB0F000) == 0x0320F000:
            if w & (1 << 22):
                return K_EXC
            return K_MSR if (w >> 16) & 7 else None             # c/x/s fields; flags-only is harmless
        if (w & 0x0E500000) == 0x08500000:
            return K_EXC                                         # ldm ^ / stm ^
        if (w & 0x0C10F000) == 0x0010F000 and (w & 0x0F900000) != 0x01100000 and (w >> 21) & 15 not in (8, 9, 10, 11):
            return K_EXC                                         # <op>s pc, ... (exception return)
        if (w & 0x0F000010) == 0x0E000010 and (w >> 8) & 15 in (14, 15):
            return K_CP
        return None

    def scan_user_code(self):
        rs = self.user_ranges()
        self.cnt['user_changed_ranges'] = len(rs)
        self.user_bytes = sum(b - a for a, b in rs)
        insns, data, seeds = self.descend(rs)
        self.cnt['patchcode_seeds'] = len(seeds)
        self.cnt['patchcode_insns_thumb'] = sum(1 for t in insns.values() if t)
        self.cnt['patchcode_insns_arm'] = sum(1 for t in insns.values() if not t)
        found = []
        for a, thumb in sorted(insns.items()):
            if thumb:
                h = self.base.w16(a)
                if h & 0xFF00 == 0xDF00:
                    num = h & 0xFF
                    ext = self.base.w16(a + 2) if num == 0xC7 else None
                    found.append((a, True, h, self.svc_kind(num), num, ext,
                                  'svc 0x%x%s' % (num, ' ext 0x%x' % ext if ext is not None else '')))
            else:
                w = self.base.w32(a)
                k = self.classify_arm(w)
                if k == 'svc':
                    num = w & 0xFFFFFF
                    found.append((a, False, w, self.svc_kind(num), num, None, 'svc 0x%x' % num))
                elif k:
                    found.append((a, False, w, k, 0, None, '%s %08x' % (KNAME[k], w)))
        self.patchscan = []
        for a, thumb, orig, kind, num, ext, txt in found:
            if a in self.sites or a in self.edits or self.owner(a):
                continue
            self.add_site(a, thumb, orig, kind, num, F_PATCHSCAN, 'patchscan', ext)
            self.patchscan.append((a, thumb, txt))
            self.cnt['patchscan_' + KNAME[kind]] += 1
        # cross-check with the old window heuristic (report only)
        hfound = set(x[0] for x in self.heuristic_scan(rs))
        dfound = set(x[0] for x in found)
        self.heur_only = sorted(hfound - dfound)
        self.desc_only = sorted(dfound - hfound)
        self.seeds = seeds
        self.cov = (len(insns), len(data))

    # ------------------------------------------------------------------ outputs
    def write_outputs(self):
        od = self.a.out_dir
        # sha
        hb = self.base.sha256()
        self.out.m.flush()
        ho = self.out.sha256()
        # merge adjacent edits for the compact list
        merged = []
        for a in sorted(self.edits):
            old, new, kind = self.edits[a]
            if merged and merged[-1][0] + len(merged[-1][2]) == a and merged[-1][3] == kind and len(merged[-1][2]) < 64:
                m = merged[-1]
                merged[-1] = (m[0], m[1] + old, m[2] + new, kind)
            else:
                merged.append((a, old, new, kind))
        sites = sorted(self.sites.items())
        body = bytearray()
        for a, old, new, kind in merged:
            body += struct.pack('<IHH', a - BASE, len(new), kind) + old + new
            body += b'\0' * (-len(body) % 4)
        for a, (orig, arg, imm, kind, flags, src) in sites:
            body += struct.pack('<IIIHBB', a, orig, arg, imm, kind, flags)
        for addr, slot, mode, stub in sorted(self.hle):
            body += struct.pack('<IHBB24s', addr, 0xFFFF if slot is None else slot, ['A', 'T', 'LIT', 'RET'].index(mode),
                                0, stub.encode()[:23])
        hdr = struct.pack('<8sIIIIII32s32s32s', b'EL71PTCH', 1, SIZE, len(merged), len(sites), len(self.hle),
                          SLOT_BASE, hb, ho, b'')
        assert len(hdr) == 128
        with open(os.path.join(od, 'patches.bin'), 'wb') as f:
            f.write(hdr + body)
        self.cnt['patches_bin_bytes'] = len(hdr) + len(body)
        self.cnt['patches_bin_edits'] = len(merged)
        with open(os.path.join(od, 'el71-native.sites.tsv'), 'w') as f:
            f.write('# addr\tmode\torig\tkind\targ\tudf_imm\tflags\tsource\n')
            for a, (orig, arg, imm, kind, flags, src) in sites:
                fl = '|'.join(n for b, n in ((F_THUMB, 'THUMB'), (F_COND, 'COND'), (F_EXT, 'EXT'),
                                             (F_PATCHSCAN, 'PATCHSCAN'), (F_DEAD, 'DEAD')) if flags & b) or '-'
                f.write('%08X\t%s\t%0*x\t%s\t0x%x\t0x%x\t%s\t%s\n' % (a, 'T' if flags & F_THUMB else 'A',
                        4 if flags & F_THUMB else 8, orig, KNAME[kind], arg, imm, fl, src))
        self.sha_out = ho.hex()

    # ------------------------------------------------------------------ verification
    def verify(self):
        ok = True
        # 1. byte diff base vs out == exactly the edit list
        want = bytearray()
        spans = sorted((a - BASE, a - BASE + len(v[1])) for a, v in self.edits.items())
        CH = 1 << 20
        ndiff = 0
        diff_outside = []
        si = 0
        for off in range(0, SIZE, CH):
            a, b = self.base.chunk(off, CH), self.out.chunk(off, CH)
            if a == b:
                continue
            for k in range(CH):
                if a[k] != b[k]:
                    ndiff += 1
                    x = off + k
                    while si < len(spans) and spans[si][1] <= x:
                        si += 1
                    if not (si < len(spans) and spans[si][0] <= x < spans[si][1]):
                        diff_outside.append(x)
        self.p('verify: %d bytes differ base->out; outside the edit list: %d' % (ndiff, len(diff_outside)))
        if diff_outside:
            ok = False
            self.p('  FAIL first:', ' '.join('%08X' % (BASE + x) for x in diff_outside[:10]))
        # 2. every census site is patched, covered or explicitly skipped
        skipped = set(a for a, _ in self.skipped)
        miss = []
        for l in open(self.a.sites, encoding='utf-8'):
            if l.startswith('#'):
                continue
            f = l.rstrip('\n').split('\t')
            if 'likely-data' in f[9] or f[3] in LEAVE:
                continue
            a = int(f[0], 16)
            if a < 0x10000:
                a = iram_to_flash(a)
            if a in skipped or self.owner(a):
                continue
            if f[1] == 'THUMB':
                h = self.out.w16(a)
                if h != THUMB_NOP and h & 0xFF00 != 0xDE00:
                    miss.append(a)
            else:
                w = self.out.w32(a)
                if w != ARM_NOP and w & 0xFFF000F0 != 0xE7F000F0:
                    miss.append(a)
        self.p('verify: census sites still dangerous in the output: %d' % len(miss))
        if miss:
            ok = False
            self.p('  FAIL:', ' '.join('%08X' % a for a in miss[:20]))
        # 3. sampled disassembly of the output
        samples = []
        by = collections.defaultdict(list)
        for a, v in sorted(self.edits.items()):
            by[v[2]].append(a)
        for kind, lst in sorted(by.items()):
            for a in lst[:: max(1, len(lst) // 3)][:3]:
                thumb = (a in self.sites and self.sites[a][4] & F_THUMB) or (kind == K_SVC_NOP and len(self.edits[a][1]) == 2)
                d = self.objdump_out(a, a + len(self.edits[a][1]), thumb)
                samples.append('  %-9s %08X  %s  ->  %s' % (KNAME[kind], a, self.edits[a][0][::-1].hex(), ' ; '.join(d)))
        self.p('verify: sample disassembly of the output (objdump):')
        for s in samples:
            self.p(s)
        return ok

    def objdump_out(self, lo, hi, thumb):
        args = ['arm-none-eabi-objdump', '-D', '-b', 'binary', '-marm', '-m', 'armv5te']
        if thumb:
            args += ['-M', 'force-thumb']
        args += ['--adjust-vma=0x%x' % BASE, '--start-address=0x%x' % lo, '--stop-address=0x%x' % hi, self.a.out]
        r = []
        for l in subprocess.run(args, capture_output=True, text=True).stdout.splitlines():
            p = l.split('\t')
            if len(p) >= 3 and p[0].strip().endswith(':'):
                r.append((p[2] + ' ' + (p[3] if len(p) > 3 else '')).strip())
        return r

    def rescan(self):
        vd = os.path.join(self.a.out_dir, 'verify')
        os.makedirs(vd, exist_ok=True)
        os.makedirs(os.path.join(self.a.out_dir, 'scratch'), exist_ok=True)   # B-scan.py puts IRAM copies there
        t = time.time()
        subprocess.run([sys.executable, os.path.join(ROOT, 'research', 'B-scan.py'), self.a.out, vd],
                       stdout=subprocess.DEVNULL, check=True)
        bad = collections.Counter()
        badl = []
        for l in open(os.path.join(vd, 'B-insn-sites.tsv'), encoding='utf-8'):
            if l.startswith('#'):
                continue
            f = l.rstrip('\n').split('\t')
            if 'likely-data' in f[9] or f[3] in LEAVE:
                continue
            a = int(f[0], 16)
            fa = iram_to_flash(a) if a < 0x10000 else a
            if self.in_body(fa) or self.owner(fa):
                bad['inside HLE body (dead)'] += 1
                continue
            if fa in set(x for x, _ in self.skipped):
                bad['skipped (user-changed)'] += 1
                continue
            bad[f[3]] += 1
            badl.append('%s %s %s %s' % (f[0], f[1], f[2], f[6]))
        self.p('rescan: B-scan.py on the output (%.0f s): remaining dangerous sites by class: %s' % (
            time.time() - t, dict(bad)))
        for x in badl[:30]:
            self.p('  LEFT', x)
        return not badl

    # ------------------------------------------------------------------ main
    def run(self):
        t0 = time.time()
        a = self.a
        os.makedirs(a.out_dir, exist_ok=True)
        tmp = a.out + '.tmp'
        shutil.copyfile(a.base, tmp)
        self.base = Img(a.base)
        self.stock = Img(a.stock)
        self.out = Img(tmp, write=True)
        a_out = a.out
        a.out = tmp
        self.load_hle()
        self.load_alias()
        self.load_sites()
        self.scan_user_code()
        self.load_vkp()
        ok = self.verify()
        a.out = a_out
        self.out.m.flush()
        self.write_outputs()
        self.out.m.close()
        self.out.f.close()
        os.replace(tmp, a.out)
        if a.rescan:
            ok = self.rescan() and ok
        self.report(time.time() - t0, ok)
        return ok

    def report(self, dt, ok):
        c = self.cnt
        L = []
        L.append('mkimage report  %s' % time.strftime('%Y-%m-%d %H:%M:%S'))
        L.append('base   %s' % self.a.base)
        L.append('stock  %s' % self.a.stock)
        L.append('output %s  sha256 %s' % (self.a.out, self.sha_out))
        L.append('time %.1f s, peak RSS %d MB' % (dt, rss_mb()))
        L.append('')
        L.append('== counts')
        svc0 = c['SVC_NOP_A'] + c['SVC_NOP_T'] + c['SVC_NOP_A_dead'] + c['SVC_NOP_T_dead']
        udf = sum(v for k, v in c.items() if k.split('_A')[0].split('_T')[0] in
                  ('SVC_SEXIT', 'SVC_4', 'SVC_SWI', 'MRS_CPSR', 'MSR_CPSR', 'EXC', 'CP'))
        L.append('svc 0 -> nop              %d' % svc0)
        L.append('udf (all trap sites)      %d' % udf)
        L.append('HLE entries A/T           %d / %d   (slots used %d)' % (c['hle_A'], c['hle_T'], c['hle_slots']))
        L.append('HLE veneer literals       %d' % c['hle_LIT'])
        L.append('bx lr stubs               %d' % c['hle_RET'])
        L.append('sites covered by HLE entry bytes %d' % c['covered_by_hle'])
        L.append('skipped (user-changed)    %d' % c['skip_user_changed'])
        L.append('user patch code: %d changed ranges, %d bytes scanned' % (c['user_changed_ranges'], self.user_bytes))
        L.append('patches.bin               %d bytes, %d merged edits, %d trap sites, %d HLE rows' % (
            c['patches_bin_bytes'], c['patches_bin_edits'], len(self.sites), len(self.hle)))
        L.append('')
        L.append('== by kind (_A ARM, _T THUMB, _dead = inside an HLE\'d body)')
        for k in sorted(c):
            L.append('  %-28s %d' % (k, c[k]))
        L.append('')
        L.append('== skipped sites')
        for a, why in self.skipped:
            L.append('  %08X  %s' % (a, why))
        L.append('')
        L.append('== user patch code: recursive descent from %d seeds, %d instructions, %d literal words' % (
            len(self.seeds), self.cov[0], self.cov[1]))
        L.append('   heuristic-only candidates NOT patched (look like svc in data or unreached code): %s' % (
            ' '.join('%08X' % a for a in self.heur_only) or '-'))
        L.append('   found by descent only: %s' % (' '.join('%08X' % a for a in self.desc_only) or '-'))
        L.append('== user patch code findings (PATCHSCAN, patched)')
        for a, thumb, txt in self.patchscan:
            L.append('  %08X %s %s' % (a, 'T' if thumb else 'A', txt))
        L.append('')
        L.append('== log')
        L += self.log
        L.append('')
        L.append('RESULT: %s' % ('OK' if ok else 'FAIL'))
        open(os.path.join(self.a.out_dir, 'mkimage-report.txt'), 'w').write('\n'.join(L) + '\n')
        print('\n'.join(L[:20]))
        print('RESULT: %s' % ('OK' if ok else 'FAIL'))


def rss_mb():
    try:
        for l in open('/proc/self/status'):
            if l.startswith('VmHWM:'):
                return int(l.split()[1]) // 1024
    except OSError:
        pass
    return -1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--base', default=FW + '/el71-emu.bin' if FW.startswith(ROOT) else B + '/fwsrc/emu/el71-emu.bin')
    ap.add_argument('--stock', default=FW + '/EL71v45.bin' if FW.startswith(ROOT) else B + '/flashes/EL71v45.bin')
    ap.add_argument('--sites', default=ROOT + '/research/B-insn-sites.tsv')
    ap.add_argument('--hle', default=ROOT + '/patches/hle.tsv')
    ap.add_argument('--alias', default=ROOT + '/patches/mmio-alias.tsv')
    ap.add_argument('--vkp', default=ROOT + '/patches/vkp.list', help="VKP list (netfw); '' = none")
    ap.add_argument('--out-dir', default=ROOT + '/build')
    ap.add_argument('--out', default=None, help='default OUT_DIR/el71-native.bin')
    ap.add_argument('--rescan', action='store_true', help='re-run research/B-scan.py on the output')
    a = ap.parse_args()
    a.out = a.out or os.path.join(a.out_dir, 'el71-native.bin')
    sys.exit(0 if Builder(a).run() else 1)


if __name__ == '__main__':
    main()
