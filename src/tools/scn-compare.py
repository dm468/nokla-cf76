#!/usr/bin/env python3
"""scn-compare.py OUTDIR [REFDIR]: compare scenario shots OUTDIR/NN-NAME.png with REFDIR/NAME.png (scn/ref).

Metric of fwsrc/emu/run.py / DESIGN M1-T10: only rows y >= 60 (status bar, date and clock masked); a pixel
differs if any channel differs by > 24; a shot matches if <= 3 % of the pixels differ.  Writes
OUTDIR/NN-NAME.diff.png (differing pixels red over a dimmed shot).  Exit 0 = all compared shots match,
1 = some differ, 2 = nothing to compare.
"""
import os, re, sys
from PIL import Image, ImageChops

out = sys.argv[1]
ref = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scn', 'ref')
Y0, THR, MAXFRAC = 60, 24, 0.03
n = bad = 0
for f in sorted(os.listdir(out)):
    m = re.match(r'^(\d\d)-(.+)\.png$', f)
    if not m or f.endswith('.diff.png'):
        continue
    rp = os.path.join(ref, m.group(2) + '.png')
    if not os.path.exists(rp):
        print('%-24s no reference %s' % (f, rp))
        continue
    a = Image.open(os.path.join(out, f)).convert('RGB')
    b = Image.open(rp).convert('RGB')
    if a.size != b.size:
        print('%-24s size %s != reference %s' % (f, a.size, b.size))
        n += 1; bad += 1
        continue
    box = (0, Y0, a.width, a.height)
    d = ImageChops.difference(a.crop(box), b.crop(box))
    mask = Image.eval(d.split()[0], lambda v: 255 if v > THR else 0)
    for ch in d.split()[1:]:
        mask = ImageChops.lighter(mask, Image.eval(ch, lambda v: 255 if v > THR else 0))
    frac = mask.histogram()[255] / float(mask.width * mask.height)
    ok = frac <= MAXFRAC
    n += 1; bad += not ok
    vis = Image.eval(a, lambda v: v // 3)
    full = Image.new('L', a.size, 0); full.paste(mask, (0, Y0))
    vis.paste((255, 0, 0), (0, 0), full)
    vis.save(os.path.join(out, f[:-4] + '.diff.png'))
    print('%-24s %5.1f %% differ below y=%d  %s' % (f, frac * 100, Y0, 'OK' if ok else 'DIFF'))
if not n:
    print('nothing to compare')
    sys.exit(2)
print('%d/%d shots match the reference' % (n - bad, n))
sys.exit(1 if bad else 0)
