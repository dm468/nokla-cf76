#!/usr/bin/env python3
"""raw2png.py OUTDIR: convert fb0 read-backs OUTDIR/NN-NAME.raw written by tools/phone/evinj (M2-T5 `shot NAME`)
into OUTDIR/NN-NAME.png (skips NN-fb.raw, those belong to tools/fb-compare.py).  Raw = /dev/graphics/fb0 of the
Nokia 2780: 240x320 RGB565 little-endian, 512-byte stride (the runner's --fb uses RGB565, rot 0 on this phone).
Then compare them with scn/ref like scenario shots: python3 tools/scn-compare.py OUTDIR."""
import os, re, sys
from PIL import Image

W, H, STRIDE = 240, 320, 512
out = sys.argv[1]
n = 0
for f in sorted(os.listdir(out)):
    m = re.match(r'^(\d\d)-(.+)\.raw$', f)
    if not m or m.group(2) == 'fb':
        continue
    data = open(os.path.join(out, f), 'rb').read()
    if len(data) < STRIDE * (H - 1) + W * 2:
        print('%s: short read-back (%d bytes)' % (f, len(data)))
        continue
    img = Image.new('RGB', (W, H))
    px = img.load()
    for y in range(H):
        for x in range(W):
            o = y * STRIDE + 2 * x
            p = data[o] | data[o + 1] << 8
            r5, g6, b5 = p >> 11, (p >> 5) & 63, p & 31
            px[x, y] = ((r5 << 3) | (r5 >> 2), (g6 << 2) | (g6 >> 4), (b5 << 3) | (b5 >> 2))
    img.save(os.path.join(out, f[:-4] + '.png'))
    n += 1
print('raw2png: %d read-backs converted' % n)
sys.exit(0 if n else 2)
