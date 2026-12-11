#!/usr/bin/env python3
"""rtp-native.py HLE_TSV [OUT] — native-ranges.tsv for the runtime patches (runner/include/rtpatch.h).

Function bodies that el71-native replaces by HLE stubs (hle.tsv rows A / T / RET; body length from
fw/functions.tsv, clipped at the next entry, as tools/mkimage.py load_hle).  A runtime VKP that changes a byte
inside such a body would have no effect, so the runner refuses it ("el71-native").  Entries themselves are also in
patches.bin; this file adds the rest of the bodies.  Install next to the image: img/native-ranges.tsv.
Output lines: LO HI NAME (hex, HI exclusive)."""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
B = os.path.dirname(ROOT)                            # builds/ (fwsrc/), as tools/mkimage.py
# release tree: firmware function table in src/fw/ (the development tree had it in ../fwsrc), as tools/mkimage.py
FW = os.path.join(ROOT, 'fw') if os.path.isdir(os.path.join(ROOT, 'fw')) else os.path.join(B, 'fwsrc', 'fw')


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    funcs = {}
    for l in open(os.path.join(FW, 'functions.tsv'), encoding='utf-8'):
        if l.startswith('#'):
            continue
        f = l.split('\t')
        if len(f) > 2 and f[2].isdigit() and int(f[2]) > 1:
            funcs[int(f[0], 16) & ~1] = int(f[2])
    bodies = []
    for l in open(sys.argv[1], encoding='utf-8'):
        if l.startswith('#') or not l.strip():
            continue
        f = l.rstrip('\n').split('\t')
        addr, mode, stub = int(f[0], 16) & ~1, f[1], f[3]
        if mode == 'A':
            n = max(funcs.get(addr, 8), 8)
        elif mode == 'T':
            n = max(funcs.get(addr, 12), 12)
        elif mode == 'RET':
            n = max(funcs.get(addr, 4), 4)
        else:
            continue
        bodies.append([addr, addr + n, stub])
    bodies.sort()
    for i in range(len(bodies) - 1):
        if bodies[i][1] > bodies[i + 1][0]:
            bodies[i][1] = bodies[i + 1][0]
    out = open(sys.argv[2], 'w') if len(sys.argv) > 2 else sys.stdout
    out.write('# HLE function bodies replaced by el71-native (tools/rtp-native.py %s): lo hi name\n'
              % os.path.basename(sys.argv[1]))
    for lo, hi, name in bodies:
        out.write('%08x %08x %s\n' % (lo, hi, name[:23]))


if __name__ == '__main__':
    main()
