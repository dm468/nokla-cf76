#!/usr/bin/env python3
"""el71dump.py - read an EL71 crash memory dump (crash-YYYYMMDD-HHMMSS.ram.gz, runner src/crashdump.c).

  el71dump.py DUMP info                    metadata + list of dumped runs
  el71dump.py DUMP x ADDR [LEN]            hex dump of guest memory (default 0x100 bytes; gaps read as zero)
  el71dump.py DUMP w ADDR [N]              N 32-bit words (default 16)
  el71dump.py DUMP ws ADDR                 a WSHDR at ADDR: body pointer, length, text
  el71dump.py DUMP extract ADDR LEN OUT    raw bytes of [ADDR, ADDR+LEN) to OUT
  el71dump.py DUMP elf OUT [--flash IMG]   ELF32 ARM core with one PT_LOAD per run (+ the flash image at A0000000
                                           with --flash): Ghidra File > Import (format ELF) or
                                           gdb-multiarch -ex 'target core OUT'
Ghidra, without ELF: File > Add To Program > raw .bin from `extract`, base address = ADDR.
Pages not in any run were all zero or unmapped (VM window pages the firmware had not mapped)."""
import struct
import sys
import zlib


class Dump:
    def __init__(self, path):
        # zlib, not gzip.open: a dump cut short (runner killed while writing, *.ram.gz.part) still gives its data
        z = zlib.decompressobj(31)
        parts, self.note = [], ''
        with open(path, 'rb') as f:
            while True:
                b = f.read(1 << 20)
                if not b:
                    break
                try:
                    parts.append(z.decompress(b))
                except zlib.error as e:
                    self.note = 'corrupt gzip (%s): data up to there' % e
                    break
        if not self.note and not z.eof:
            self.note = 'gzip stream truncated (runner stopped while writing): data up to there'
        self.data = b''.join(parts)
        end = self.data.index(b'\nend\n')
        hdr = self.data[:end].decode('utf-8', 'replace').split('\n')
        if not hdr[0].startswith('EL71RAM '):
            raise SystemExit('not an EL71 dump')
        self.version = int(hdr[0].split()[1])
        self.meta, self.runs = [], []
        for ln in hdr[1:]:
            if ln.startswith('run '):
                _, name, base, size, off = ln.split()
                self.runs.append((name, int(base, 16), int(size, 16), int(off, 16)))
            elif ln:
                k, _, v = ln.partition(': ')
                self.meta.append((k, v))

    def read(self, addr, n):
        out = bytearray(n)
        for name, base, size, off in self.runs:
            lo, hi = max(addr, base), min(addr + n, base + size)
            if lo < hi:
                b = self.data[off + lo - base:off + hi - base]
                out[lo - addr:lo - addr + len(b)] = b          # a cut run: the rest stays zero
        return bytes(out)

    def u32(self, a):
        return struct.unpack('<I', self.read(a, 4))[0]


def hexdump(d, addr, b):
    for i in range(0, len(b), 16):
        row = b[i:i + 16]
        print('%08x  %-48s %s' % (addr + i, ' '.join('%02x' % c for c in row),
                                  ''.join(chr(c) if 32 <= c < 127 else '.' for c in row)))


def write_elf(d, out, flash=None):
    segs = [(base, d.data[off:off + size]) for _, base, size, off in d.runs]
    segs = [(base, b) for base, b in segs if b]                 # runs missing from a partial dump
    if flash:
        segs.insert(0, (0xA0000000, open(flash, 'rb').read()))
    n = len(segs)
    ehsize, phsize = 52, 32
    off = ehsize + phsize * n
    off = (off + 0xFFF) & ~0xFFF
    ph, body = b'', []
    for base, b in segs:
        ph += struct.pack('<IIIIIIII', 1, off, base, base, len(b), len(b), 7, 0x1000)
        body.append((off, b))
        off = (off + len(b) + 0xFFF) & ~0xFFF
    eh = struct.pack('<4sBBBB8xHHIIIIIHHHHHH', b'\x7fELF', 1, 1, 1, 0, 4, 40, 1, 0, ehsize, 0, 0x05000000,
                     ehsize, phsize, n, 40, 0, 0)
    with open(out, 'wb') as f:
        f.write(eh + ph)
        for o, b in body:
            f.seek(o)
            f.write(b)
    print('%s: %d segments' % (out, n))


def main(a):
    if len(a) < 2:
        raise SystemExit(__doc__)
    d = Dump(a[0])
    cmd = a[1]
    num = lambda s: int(s, 16) if not s.startswith('0x') else int(s, 0)
    if cmd == 'info':
        for k, v in d.meta:
            print('%-12s %s' % (k + ':', v))
        tot = 0
        for name, base, size, off in d.runs:
            tot += size
        print('runs: %d, %.1f MB' % (len(d.runs), tot / 1048576))
        if d.note:
            print('NOTE: ' + d.note)
        cut = 0
        for name, base, size, off in d.runs:
            have = max(0, min(size, len(d.data) - off))
            st = '' if have == size else ('  CUT: %x of %x bytes' % (have, size) if have else '  MISSING (dump stopped early)')
            cut += have != size
            print('  %-7s %08x-%08x %8x%s' % (name, base, base + size, size, st))
        if cut:
            print('PARTIAL dump: %d runs cut or missing (read as zero)' % cut)
    elif cmd == 'x':
        addr = num(a[2]); n = num(a[3]) if len(a) > 3 else 0x100
        hexdump(d, addr, d.read(addr, n))
    elif cmd == 'w':
        addr = num(a[2]); n = int(a[3]) if len(a) > 3 else 16
        for i in range(0, n, 8):
            print('%08x: %s' % (addr + 4 * i, ' '.join('%08x' % d.u32(addr + 4 * (i + k)) for k in range(min(8, n - i)))))
    elif cmd == 'ws':
        addr = num(a[2]); body = d.u32(addr)
        ln = struct.unpack('<H', d.read(body, 2))[0]
        txt = d.read(body + 2, 2 * min(ln, 512)).decode('utf-16-le', 'replace')
        print('ws %08x: body %08x, maxlen %d, len %d: %r' % (addr, body, struct.unpack('<H', d.read(addr + 4, 2))[0], ln, txt))
    elif cmd == 'extract':
        addr, n = num(a[2]), num(a[3])
        open(a[4], 'wb').write(d.read(addr, n))
    elif cmd == 'elf':
        fl = a[a.index('--flash') + 1] if '--flash' in a else None
        write_elf(d, a[2], fl)
    else:
        raise SystemExit(__doc__)


if __name__ == '__main__':
    main(sys.argv[1:])
