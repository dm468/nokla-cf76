#!/usr/bin/env python3
"""fb-compare.py OUTDIR: compare fb0 read-backs OUTDIR/NN-fb.raw (M2-T4, tools/phone/runh.sh FB=1) with the
runner's own scenario shots OUTDIR/NN-NAME.png taken ~1 s earlier.

Raw format: /dev/graphics/fb0 of the Nokia 2780 = 240x320 RGB565 little-endian, 512-byte stride (first 320 lines).
If OUTDIR/run.log says the backend used BGR565 or --fb-rot 180, the read-back is converted back first.
Writes OUTDIR/NN-fb.png (the read-back as an image).  Prints, per pair, the number of differing pixels (exact
compare after the same 565->888 expansion as the runner's PNG writer) and their bounding box.
If run.log has the runner's push log ("fb push N frame F fb+T s crc=X", printed at exit), the read-back's crc32 is
also looked up there: a hit proves the panel memory holds exactly a frame the runner pushed (shots may differ from
a later read-back only by what changed in between: blinking icons, a popup after a key...).
Exit 0 = every read-back equals its shot, 1 = some differ, 2 = nothing to compare.
"""
import os, re, sys, struct, zlib
from PIL import Image

W, H, STRIDE = 240, 320, 512
out = sys.argv[1]
log = open(os.path.join(out, 'run.log'), errors='replace').read() if os.path.exists(os.path.join(out, 'run.log')) else ''
bgr = 'BGR565' in log
rot = 180 if re.search(r'backend on .* rot 180', log) else 0
# push log of the runner (src/fb.c, at exit): crc32 of the 240x320 RGB565 LE frame it put on the panel
pushes = {}
for m in re.finditer(r'fb +push (\d+) frame (\d+) fb\+([\d.]+) s crc=([0-9a-f]{8})', log):
    pushes[int(m.group(4), 16)] = (int(m.group(1)), int(m.group(2)), m.group(3))   # latest push with this content


def raw_crc(data):
    """crc32 of the runner frame the read-back shows (undo BGR / rotation, pack 240x320 without stride)"""
    pix = []
    for y in range(H):
        pix.extend(struct.unpack_from('<%dH' % W, data, y * STRIDE))
    if bgr:
        pix = [(p >> 11) | (p & 0x07E0) | ((p & 31) << 11) for p in pix]
    if rot == 180:
        pix.reverse()
    return zlib.crc32(struct.pack('<%dH' % (W * H), *pix)) & 0xFFFFFFFF


def raw_to_img(data):
    img = Image.new('RGB', (W, H))
    px = img.load()
    for y in range(H):
        row = data[y * STRIDE:y * STRIDE + W * 2]
        for x in range(W):
            p = row[2 * x] | row[2 * x + 1] << 8
            if bgr:
                p = (p >> 11) | (p & 0x07E0) | ((p & 31) << 11)
            r5, g6, b5 = p >> 11, (p >> 5) & 63, p & 31
            c = ((r5 << 3) | (r5 >> 2), (g6 << 2) | (g6 >> 4), (b5 << 3) | (b5 >> 2))
            if rot == 180:
                px[W - 1 - x, H - 1 - y] = c
            else:
                px[x, y] = c
    return img


files = sorted(os.listdir(out))
n = bad = 0
for f in files:
    m = re.match(r'^(\d\d)-fb\.raw$', f)
    if not m:
        continue
    shots = [g for g in files if re.match(r'^%s-(?!fb\.)[^.]+\.png$' % m.group(1), g)]
    data = open(os.path.join(out, f), 'rb').read()
    if len(data) < STRIDE * H:
        print('%-14s short read-back (%d bytes)' % (f, len(data)))
        n += 1; bad += 1
        continue
    img = raw_to_img(data)
    img.save(os.path.join(out, m.group(1) + '-fb.png'))
    c = raw_crc(data)
    if pushes:
        p = pushes.get(c)
        print('%-14s crc %08x %s' % (f, c, '= runner push #%d (frame %d, fb+%s s)' % p if p else
                                     'NOT among the %d logged runner pushes' % len(pushes)))
        if not p:
            n += 1; bad += 1
    rgb = img.tobytes()
    nz = sum(1 for i in range(0, len(rgb), 3) if rgb[i:i + 3] != b'\0\0\0')
    if not shots:
        print('%-14s no shot NN-NAME.png to compare (non-black pixels %d)' % (f, nz))
        continue
    shot = Image.open(os.path.join(out, shots[0])).convert('RGB')
    a, b = img.load(), shot.load()
    diff = [(x, y) for y in range(H) for x in range(W) if a[x, y] != b[x, y]]
    n += 1
    if diff:
        bad += 1
        xs = [d[0] for d in diff]; ys = [d[1] for d in diff]
        print('%-14s vs %-18s %6d pixels differ, bbox x %d..%d y %d..%d (non-black %d)'
              % (f, shots[0], len(diff), min(xs), max(xs), min(ys), max(ys), nz))
    else:
        print('%-14s vs %-18s identical (non-black pixels %d of %d)' % (f, shots[0], nz, W * H))
if not n:
    sys.exit(2)
print('fb-compare: %d/%d read-backs identical to the runner shots' % (n - bad, n))
sys.exit(1 if bad else 0)
