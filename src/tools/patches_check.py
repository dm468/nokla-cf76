#!/usr/bin/env python3
"""patches_check.py - independent reader/checker of build/patches.bin (format: see tools/mkimage.py docstring).

usage: patches_check.py [patches.bin] [base.bin] [out.bin]
Checks: header + sha256 of base and output, every edit's old bytes == base and new bytes == output,
every trap site holds a udf in the output (ARM E7F000F0 class / THUMB DExx) with the recorded imm,
every HLE row's bytes, and that base+edits == output byte for byte (streamed, no 64 MB buffers).
Also usable as reference code for the phone-side `el71img apply` (M2-T1) and the runner's site-table loader.
"""
import hashlib, os, struct, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
B = os.path.dirname(ROOT)
BASE = 0xA0000000
KIND = {1: 'SVC_NOP', 2: 'SVC_SEXIT', 3: 'SVC_4', 4: 'SVC_SWI', 5: 'MRS_CPSR', 6: 'MSR_CPSR', 7: 'EXC', 8: 'CP',
        16: 'HLE_A', 17: 'HLE_T', 18: 'HLE_LIT', 19: 'HLE_RET', 20: 'MMIO_ALIAS', 21: 'VKP'}


def parse(buf):
    magic, ver, size, ne, ns, nh, slot_base, hb, ho = struct.unpack_from('<8sIIIIII32s32s', buf, 0)
    assert magic == b'EL71PTCH' and ver == 1, 'bad header'
    p = 128
    edits = []
    for _ in range(ne):
        off, ln, kind = struct.unpack_from('<IHH', buf, p)
        p += 8
        old, new = buf[p:p + ln], buf[p + ln:p + 2 * ln]
        p += 2 * ln
        p += -p % 4
        edits.append((off, kind, old, new))
    sites = []
    for _ in range(ns):
        sites.append(struct.unpack_from('<IIIHBB', buf, p))
        p += 16
    hle = []
    for _ in range(nh):
        a, slot, mode, _r, stub = struct.unpack_from('<IHBB24s', buf, p)
        hle.append((a, slot, mode, stub.rstrip(b'\0').decode()))
        p += 32
    assert p == len(buf), 'trailing bytes: %d != %d' % (p, len(buf))
    return dict(size=size, slot_base=slot_base, sha_base=hb, sha_out=ho, edits=edits, sites=sites, hle=hle)


def sha(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for blk in iter(lambda: f.read(1 << 20), b''):
            h.update(blk)
    return h.digest()


def main():
    pb = sys.argv[1] if len(sys.argv) > 1 else ROOT + '/build/patches.bin'
    base = sys.argv[2] if len(sys.argv) > 2 else B + '/fwsrc/emu/el71-emu.bin'
    out = sys.argv[3] if len(sys.argv) > 3 else ROOT + '/build/el71-native.bin'
    P = parse(open(pb, 'rb').read())
    err = 0
    if sha(base) != P['sha_base']:
        print('FAIL sha256(base) mismatch'); err += 1
    if sha(out) != P['sha_out']:
        print('FAIL sha256(out) mismatch'); err += 1
    fb, fo = open(base, 'rb'), open(out, 'rb')
    for off, kind, old, new in P['edits']:
        if os.pread(fb.fileno(), len(old), off) != old:
            print('FAIL edit %08X old bytes' % (BASE + off)); err += 1
        if os.pread(fo.fileno(), len(new), off) != new:
            print('FAIL edit %08X new bytes' % (BASE + off)); err += 1
    # base + edits == out, streamed per 1 MB
    eds = sorted(P['edits'])
    i = 0
    CH = 1 << 20
    for off in range(0, P['size'], CH):
        blk = bytearray(os.pread(fb.fileno(), CH, off))
        while i < len(eds) and eds[i][0] < off + CH:
            o, _, _, new = eds[i]
            blk[o - off:o - off + len(new)] = new[:max(0, off + CH - o)]
            if o + len(new) > off + CH:      # edit straddles the block: keep its tail for the next block
                eds[i] = (off + CH, eds[i][1], b'', new[off + CH - o:])
                break
            i += 1
        if bytes(blk) != os.pread(fo.fileno(), CH, off):
            print('FAIL base+edits != out in block %08X' % (BASE + off)); err += 1
    prev = 0
    for a, orig, arg, imm, kind, flags in P['sites']:
        assert a > prev, 'sites not sorted'
        prev = a
        if flags & 1:
            h = struct.unpack('<H', os.pread(fo.fileno(), 2, a - BASE))[0]
            if h != 0xDE00 | imm:
                print('FAIL site %08X THUMB %04x imm %x' % (a, h, imm)); err += 1
        else:
            w = struct.unpack('<I', os.pread(fo.fileno(), 4, a - BASE))[0]
            if w != 0xE7F000F0 | (imm >> 4) << 8 | (imm & 15):
                print('FAIL site %08X ARM %08x imm %x' % (a, w, imm)); err += 1
    for a, slot, mode, stub in P['hle']:
        w0, w1 = struct.unpack('<II', os.pread(fo.fileno(), 8, (a & ~3) - BASE))
        sa = P['slot_base'] + 8 * slot
        good = {0: (w0, w1) == (0xE51FF004, sa), 2: w0 == sa, 3: w0 == 0xE12FFF1E}.get(mode, True)
        if not good:
            print('FAIL hle %08X %s mode %d' % (a, stub, mode)); err += 1
    kinds = {}
    for _, _, _, _, k, _ in P['sites']:
        kinds[KIND[k]] = kinds.get(KIND[k], 0) + 1
    print('patches.bin: %d bytes, %d edits, %d trap sites %s, %d HLE rows' % (
        os.path.getsize(pb), len(P['edits']), len(P['sites']), kinds, len(P['hle'])))
    print('RESULT:', 'OK' if not err else 'FAIL (%d)' % err)
    sys.exit(1 if err else 0)


if __name__ == '__main__':
    main()
