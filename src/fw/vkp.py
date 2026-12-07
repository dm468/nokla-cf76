#!/usr/bin/env python3
"""vkp.py <full.bin> <patch.vkp> <out.bin>: apply a VKP (checks the old bytes)."""
import re, sys

full, vkp, out = sys.argv[1:4]
fw = bytearray(open(full, 'rb').read())
ff_old, base, n = False, 0, 0
for line in open(vkp, encoding='cp1251', errors='replace'):
    t = line.split(';')[0].split('//')[0].strip()
    if t.startswith('#pragma'):
        ff_old = 'enable' in t if 'old_equal_ff' in t else ff_old
        continue
    if t.startswith('+'):
        base = int(t[1:], 16)
        continue
    m = re.match(r'(?:0x)?([0-9A-Fa-f]+):\s*([0-9A-Fa-f]+)(?:\s+([0-9A-Fa-f]+))?$', t)
    if not m:
        continue
    a = int(m.group(1), 16) + base
    old, new = (bytes.fromhex(m.group(2)), bytes.fromhex(m.group(3))) if m.group(3) else (None, bytes.fromhex(m.group(2)))
    if old is None:
        old = b'\xff' * len(new) if ff_old else fw[a:a + len(new)]
    if fw[a:a + len(old)] != old:
        sys.exit('old bytes differ at %07X' % a)
    fw[a:a + len(new)] = new
    n += 1
open(out, 'wb').write(fw)
print('%d lines applied -> %s' % (n, out))
