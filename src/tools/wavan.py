#!/usr/bin/env python3
# wavan.py FILE.wav... : non-silence, RMS per 100 ms, dominant pitch per 100 ms (autocorr/FFT), click/underrun check
import sys, wave, numpy as np
NOTES = ['C','C#','D','D#','E','F','F#','G','G#','A','A#','B']
def note(f):
    if f <= 0: return '-'
    n = int(round(12*np.log2(f/440.0)))+69
    return f"{NOTES[n%12]}{n//12-1}"
for p in sys.argv[1:]:
    w = wave.open(p); sr = w.getframerate(); ch = w.getnchannels(); n = w.getnframes()
    x = np.frombuffer(w.readframes(n), dtype='<i2').astype(np.float64)
    if ch > 1: x = x.reshape(-1, ch).mean(axis=1)
    print(f"== {p}: {sr} Hz x{ch}, {n} frames = {n/sr:.2f} s, peak {np.abs(x).max() if n else 0:.0f}, "
          f"rms {np.sqrt((x**2).mean()) if n else 0:.1f}, nonzero {np.count_nonzero(x)/max(n,1)*100:.1f}%")
    if n == 0: continue
    blk = sr//10
    line = []
    for i in range(0, n - blk + 1, blk):
        b = x[i:i+blk]; r = np.sqrt((b**2).mean())
        if r < 30: line.append(f"{i/sr:5.1f}s ---"); continue
        sp = np.abs(np.fft.rfft(b*np.hanning(len(b)), 8*len(b)))
        fr = np.fft.rfftfreq(8*len(b), 1/sr)
        m = (fr > 60) & (fr < 4000)
        f0 = fr[m][np.argmax(sp[m])]
        line.append(f"{i/sr:5.1f}s rms{r:6.0f} {f0:7.1f}Hz {note(f0)}")
    for l in line[:200]: print("  " + l)
    # clicks: big sample-to-sample jumps relative to local rms; runs of exact zeros inside sound (underruns)
    d = np.abs(np.diff(x)); thr = 8*np.sqrt((x**2).mean()) + 1000
    print(f"  jumps>{thr:.0f}: {np.count_nonzero(d > thr)}")
    z = (x == 0).astype(np.int8); runs = 0; cur = 0; longest = 0
    for v in z:
        if v: cur += 1
        else:
            if cur >= sr//200: runs += 1
            longest = max(longest, cur); cur = 0
    print(f"  zero runs >=5ms: {runs}, longest {longest/sr*1000:.1f} ms")
