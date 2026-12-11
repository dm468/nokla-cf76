#!/usr/bin/env python3
"""mksyms.py [OUT] — function table for the runner's crash screen (runner/src/crash.c crash_sym): patches/syms.tsv.

One line per firmware function start, sorted: "ADDR\tNAME" (ADDR hex, Thumb bit cleared).  NAME is empty for
functions without a useful name (Ghidra "addr" names fun_xxxxxxxx, switchD_ labels): the runner prints fun_ADDR.
Sources: fwsrc/fw/names.tsv (all 80k functions of the EL71 sw45 Ghidra project, with module/log/swilib names) and
el71v45-ghidra-symbols.txt (the swilib names: they win), plus a few names known from research (SExit).
Both inputs come from the Ghidra project and are not part of this release: patches/syms.tsv is the prebuilt output
(installed on the phone as /data/local/el71n/syms.tsv).
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BUILDS = os.path.dirname(ROOT)
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, 'patches', 'syms.tsv')

names = {}
for line in open(os.path.join(BUILDS, 'fwsrc', 'fw', 'names.tsv')):
    f = line.rstrip('\n').split('\t')
    if len(f) < 3:
        continue
    try:
        a = int(f[0], 16) & ~1
    except ValueError:
        continue
    n = f[1]
    if f[2] == 'addr' or n.startswith('switchD_') or n.lower().startswith('fun_'):
        n = ''
    names[a] = n
for line in open(os.path.join(BUILDS, 'el71v45-ghidra-symbols.txt')):
    f = line.split()
    if len(f) >= 3 and f[2] == 'f':
        try:
            a = int(f[1], 16) & ~1
        except ValueError:
            continue
        if 0xA0000000 <= a < 0xA4000000 and a in names:   # only real function starts (not aliases of stubs)
            names[a] = f[0]
names[0xA04D319C] = 'SExit'
names[0xA0560A34] = 'SExit_FatalHandler'
with open(OUT, 'w') as o:
    for a in sorted(names):
        o.write('%08X\t%s\n' % (a, names[a]))
print('%s: %d functions, %d named' % (OUT, len(names), sum(1 for v in names.values() if v)))
