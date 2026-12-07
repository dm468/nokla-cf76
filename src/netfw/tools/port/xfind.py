#!/usr/bin/env python3
"""EL71v45 -> other dump: find code (BL / literal-free masked) and values loaded by matched code.
usage: xfind.py <dump> code <el71 addr>...   (odd = Thumb)
       xfind.py <dump> value <el71 value>... (RAM/flash word: votes from EL71 LDR sites matched in the dump)"""
import re, struct, sys
from collections import Counter
from pathlib import Path
ROOT = Path(__file__).resolve().parents[3]
EL = (ROOT / "flashes/EL71v45.bin").read_bytes()
TG = (ROOT / sys.argv[1]).read_bytes() if not sys.argv[1].startswith('/') else open(sys.argv[1], 'rb').read()
B = 0xA0000000

def masked(buf, off, n, thumb, lit=False):
    parts = []; i = 0
    while i < n:
        if thumb:
            h = struct.unpack_from("<H", buf, off + i)[0]
            h2 = struct.unpack_from("<H", buf, off + i + 2)[0]
            if h & 0xF800 == 0xF000 and h2 & 0xE800 == 0xE800:
                parts.append(b"...."); i += 4; continue
            if lit and h & 0xF800 == 0x4800:
                parts.append(b"." + re.escape(bytes([h >> 8]))); i += 2; continue
            parts.append(re.escape(buf[off + i:off + i + 2])); i += 2
        else:
            w = struct.unpack_from("<I", buf, off + i)[0]
            if (w >> 25) & 7 == 5:
                parts.append(b"..." + re.escape(bytes([w >> 24])))
            elif lit and w & 0x0F7F0000 == 0x051F0000:
                parts.append(b".." + re.escape(bytes([(w >> 16) & 0xFF, w >> 24])))
            else:
                parts.append(re.escape(buf[off + i:off + i + 4]))
            i += 4
    return re.compile(b"".join(parts), re.S)

def find_code(off, thumb, before=0, lit=False):
    for n in (16, 24, 32, 48, 64, 96, 128, 192, 256):
        rx = masked(EL, off - before, n + before, thumb, lit)
        hits = [m.start() + before for m in rx.finditer(TG)]
        if len(hits) == 1: return hits[0], n
        if not hits: return None, n
    return None, -1

def ldr_sites(value):
    word = struct.pack("<I", value); sites = []
    p = EL.find(word)
    while p >= 0:
        if p % 4 == 0:
            for back in range(4, 1024 + 4, 2):
                a = p - back
                h = struct.unpack_from("<H", EL, a)[0]
                if h & 0xF800 == 0x4800 and ((a + 4) & ~3) + (h & 0xFF) * 4 == p: sites.append((a, True, p))
            for back in range(8, 4096 + 8, 4):
                a = p - back
                w = struct.unpack_from("<I", EL, a)[0]
                if w & 0x0F7F0000 == 0x051F0000 and w & 0x00800000 and a + 8 + (w & 0xFFF) == p: sites.append((a, False, p))
        p = EL.find(word, p + 1)
    return sites

def tg_literal(a, thumb):
    if thumb:
        h = struct.unpack_from("<H", TG, a)[0]
        if h & 0xF800 != 0x4800: return None
        pool = ((a + 4) & ~3) + (h & 0xFF) * 4
    else:
        w = struct.unpack_from("<I", TG, a)[0]
        if w & 0x0F7F0000 != 0x051F0000: return None
        pool = a + 8 + (w & 0xFFF) * (1 if w & 0x00800000 else -1)
    return pool, struct.unpack_from("<I", TG, pool)[0]

def find_value(value):
    votes = Counter()
    for delta in (0, 4, 8, 0x10, 0x20, 0x40, 0x80, 0x100):
        for a, thumb, pool in ldr_sites(value - delta):
            for before in (0, 8, 16):
                e, n = find_code(a, thumb, before, lit=True)
                if e is not None:
                    r = tg_literal(e, thumb)
                    if r: votes[r[1] + delta] += 1
                    break
        if votes: return votes, delta
    return votes, None

mode = sys.argv[2]
for s in sys.argv[3:]:
    a = int(s, 16)
    if mode == "code":
        thumb = a & 1
        for lit in (False, True):
            e, n = find_code((a & ~1) - B, thumb, lit=lit)
            if e is not None: break
        print(f"{a:08X} -> {'--------' if e is None else '%08X' % (e + B + thumb)}  n={n}{' lit-masked' if lit else ''}")
    else:
        v, d = find_value(a)
        print(f"{a:08X} -> {', '.join('%08X:%d' % (k, c) for k, c in v.most_common(5))} delta={d}")
