#!/usr/bin/env python3
"""ipc-client.py PORT SCENARIO OUTDIR: drive a runner started with --ipc 127.0.0.1:PORT over IpcProto
(elfloader3-linux common/IpcProto.h) like duke3d/tests/emu/run_elf.py: keeps the screen from SCREEN/REDRAW,
sends KEY_EVENT, saves OUTDIR/NN-NAME.png on "shot".  Scenario: wait S | key NAME [HOLD] | long NAME | shot NAME
| quit ('#' comments).  Key names: f1..f8 ret up down left right 0-9 star hash lsoft rsoft green red volup voldown.
Times are wall-clock (use the runner's own --scn for --vtime runs).  Exit 0 if at least one REDRAW arrived.
"""
import os, socket, struct, sys, threading, time, zlib

port, scen, out = int(sys.argv[1]), sys.argv[2], sys.argv[3]
os.makedirs(out, exist_ok=True)
# enum IpcKeyCode indices
KEYS = {'escape': 0, 'ret': 4, 'enter': 4, 'left': 14, 'up': 15, 'right': 16, 'down': 17,
        'f1': 28, 'f2': 29, 'f3': 30, 'f4': 31, 'f5': 32, 'f6': 33, 'f7': 34, 'f8': 35,
        'lsoft': 28, 'rsoft': 29, 'green': 30, 'red': 31, 'star': 81, 'volup': 82, 'voldown': 84, 'hash': 86}
for i in range(10):
    KEYS[str(i)] = 87 + i

sock = None
for _ in range(150):
    try:
        sock = socket.create_connection(('127.0.0.1', port))
        break
    except OSError:
        time.sleep(0.2)
if not sock:
    sys.exit('no connection to the runner on port %d' % port)
screen = {'w': 0, 'h': 0, 'buf': b'', 'redraws': 0, 'rect': None}
lock = threading.Lock()


def reader():
    data = b''
    while True:
        try:
            chunk = sock.recv(1 << 20)
        except OSError:
            return
        if not chunk:
            return
        data += chunk
        while len(data) >= 5:
            cmd, size = struct.unpack('<bI', data[:5])
            if len(data) < size:
                break
            pkt, data = data[:size], data[size:]
            with lock:
                if cmd == 0:
                    screen['w'], screen['h'] = struct.unpack('<II', pkt[5:13])
                elif cmd == 1:
                    screen['rect'] = struct.unpack('<iiii', pkt[5:21])
                    screen['buf'] = pkt[21:]
                    screen['redraws'] += 1


threading.Thread(target=reader, daemon=True).start()


def key(name, state):
    sock.sendall(struct.pack('<bIbII16s', 2, 30, state, KEYS[name], 1, b''))


def png(path, w, h, rgba):
    raw = b''.join(b'\0' + rgba[y * w * 4:(y + 1) * w * 4] for y in range(h))

    def chunk(t, d):
        c = struct.pack('>I', len(d)) + t + d
        return c + struct.pack('>I', zlib.crc32(t + d) & 0xffffffff)
    open(path, 'wb').write(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 6, 0, 0, 0)) +
                           chunk(b'IDAT', zlib.compress(raw)) + chunk(b'IEND', b''))


n = 0
for line in open(scen):
    w = line.split('#')[0].split()
    if not w:
        continue
    if w[0] == 'wait':
        time.sleep(float(w[1]))
    elif w[0] in ('key', 'long'):
        hold = 1.5 if w[0] == 'long' else float(w[2]) if len(w) > 2 else 0.2
        key(w[1], 0)
        time.sleep(hold)
        key(w[1], 1)
        time.sleep(0.3)
    elif w[0] == 'shot':
        n += 1
        with lock:
            wd, ht, buf, r, cnt = screen['w'], screen['h'], screen['buf'], screen['rect'], screen['redraws']
        if wd and len(buf) >= wd * ht * 4:
            px = bytearray(buf[:wd * ht * 4])          # BGRA -> RGBA
            px[0::4], px[2::4] = px[2::4], px[0::4]
            png('%s/%02d-%s.png' % (out, n, w[1]), wd, ht, bytes(px))
            print('shot %s (%d redraws, last rect %s)' % (w[1], cnt, r))
        else:
            print('shot %s: no screen yet' % w[1])
    elif w[0] == 'quit':
        break
with lock:
    print('redraws received: %d, screen %dx%d' % (screen['redraws'], screen['w'], screen['h']))
    ok = screen['redraws'] > 0
sock.close()
sys.exit(0 if ok else 1)
