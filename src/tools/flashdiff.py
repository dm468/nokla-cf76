#!/usr/bin/env python3
"""flashdiff.py — which 256 KB flash blocks differ between two EL71 images (M1-T7 acceptance helper).

    tools/flashdiff.py A.bin B.bin [--md5]
    tools/flashdiff.py build/el71-native.bin build/el71-native.bin.work      # what the firmware wrote
    tools/flashdiff.py --meta build/el71-native.bin.work.meta                 # blocks the runner marked written

Blocks are named from the firmware's own partition table (A08BA23C: 0x34-byte entries, +0 name pointer, +0x20 count,
+0x24 pointer to (base, size) pairs): EEFULL, FFS_0/1/2, EELITE, TEGIC, EXIT, ...  Prints only offsets, counts and
(with --md5) block hashes: never the contents (the images hold the user's IMEI/ESN, EEPROM and files).
Reads blocks one at a time (no 64 MB in RAM).
"""
import hashlib
import struct
import sys

BLOCK = 0x40000
FLASH = 0xA0000000
PTAB = 0xA08BA23C


def read(f, addr, n):
    f.seek(addr - FLASH)
    return f.read(n)


def partitions(path):
    names = {}
    with open(path, 'rb') as f:
        for i in range(16):
            e = read(f, PTAB + 0x34 * i, 0x34)
            if len(e) < 0x34:
                break
            nptr = struct.unpack_from('<I', e, 0)[0]
            cnt, lst = struct.unpack_from('<II', e, 0x20)
            if not (FLASH <= nptr < FLASH + 0x4000000) or not (FLASH <= lst < FLASH + 0x4000000) or cnt > 0x100:
                break
            name = read(f, nptr, 16).split(b'\0')[0]
            if not name or not name.isascii():
                break
            name = name.decode()
            pairs = read(f, lst, 8 * cnt)
            for k in range(cnt):
                base, size = struct.unpack_from('<II', pairs, 8 * k)
                if not (FLASH <= base < FLASH + 0x4000000) or size > 0x4000000:
                    continue
                for b in range((base - FLASH) // BLOCK, (base - FLASH + max(size, 1) - 1) // BLOCK + 1):
                    names.setdefault(b, '%s[%d]' % (name, k))
    return names


def runs(blocks, names):
    out, cur = [], None
    for b in blocks:
        n = names.get(b, '?').split('[')[0]
        if cur and b == cur[1] + 1 and n == cur[2]:
            cur[1] = b
        else:
            cur = [b, b, n]
            out.append(cur)
    return ['%08X-%08X %-8s (%d block%s)' % (FLASH + a * BLOCK, FLASH + (z + 1) * BLOCK - 1, n, z - a + 1,
                                            's' if z > a else '') for a, z, n in out]


def main(argv):
    md5 = '--md5' in argv
    argv = [a for a in argv if a != '--md5']
    if len(argv) == 2 and argv[0] == '--meta':
        dirty = None
        for line in open(argv[1]):
            if line.startswith('dirty '):
                dirty = bytes.fromhex(line.split()[1])
            if line.startswith('base '):
                base = line.split(None, 1)[1].strip()
        blocks = [i for i in range(len(dirty) * 8) if dirty[i >> 3] >> (i & 7) & 1]
        names = partitions(argv[1][:-len('.meta')])
        print('%d blocks written by the firmware (base %s):' % (len(blocks), base))
        for r in runs(blocks, names):
            print('  ' + r)
        return 0
    if len(argv) != 2:
        print(__doc__)
        return 2
    names = partitions(argv[0])
    diff = []
    with open(argv[0], 'rb') as fa, open(argv[1], 'rb') as fb:
        b = 0
        while True:
            x, y = fa.read(BLOCK), fb.read(BLOCK)
            if not x and not y:
                break
            if x != y:
                diff.append(b)
                if md5:
                    print('  block %08X %-10s %s -> %s' % (FLASH + b * BLOCK, names.get(b, '?'),
                                                           hashlib.md5(x).hexdigest()[:12], hashlib.md5(y).hexdigest()[:12]))
            b += 1
    print('%d differing blocks:' % len(diff))
    for r in runs(diff, names):
        print('  ' + r)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
