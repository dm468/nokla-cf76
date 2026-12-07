"""VKP parsing helpers: (address, new bytes, old bytes or None) records, absolute addresses."""
import re

def records(path):
    """yield (abs_addr, new: bytes, old: bytes|None). Handles +offset, 0x words, old_equal_ff."""
    off = 0
    old_ff = False
    for raw in open(path, encoding='cp1251', errors='ignore'):
        l = raw.split(';')[0].split('//')[0].strip()
        if not l:
            continue
        if l.startswith('#pragma'):
            if 'old_equal_ff' in l:
                old_ff = 'enable' in l
            continue
        m = re.match(r'^\+(?:0x)?([0-9A-Fa-f]+)$', l)
        if m:
            off = int(m[1], 16)
            continue
        m = re.match(r'^(?:0x)?([0-9A-Fa-f]+):\s*(\S+)(?:\s+(\S+))?', l)
        if not m:
            continue
        a = int(m[1], 16) + off
        if a < 0xA0000000:
            a += 0xA0000000
        f1, f2 = m[2], m[3]
        def conv(t):
            if t.lower().startswith('0x'):
                v = int(t, 16)
                return v.to_bytes(4, 'little')
            try:
                return bytes.fromhex(t)
            except ValueError:
                return None
        if f2 is None:
            new = conv(f1)
            old = b'\xff' * len(new) if (new is not None and old_ff) else None
        else:
            old, new = conv(f1), conv(f2)
        if new is None:
            continue
        yield a, new, old

def ranges(path):
    out = sorted((a, a + len(n)) for a, n, o in records(path))
    merged = []
    for a, b in out:
        if merged and a <= merged[-1][1]:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([a, b])
    return merged
