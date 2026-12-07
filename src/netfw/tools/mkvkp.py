#!/usr/bin/env python3
"""mkvkp.py <build dir> <dump.bin> <FW> <xip|ram>: the install VKP and the remove VKP of bt-pan-fw.

Flash area (FW_CODE_BASE, up to 64 KB, must be FF in the dump):
  flash part (flash.elf: idle hook target, UI, BTPAN process, LMAN hooks), then at the next 32-byte boundary
  xip: the session image (img.elf linked there), img_desc = {its IMG_HDR address, 0, 0, 0}
  ram: the session image blob (img.elf linked at 0) + its ABS32 word index table (u16),
       img_desc = {blob address, size, table address, count}; main.c copies and relocates it on Connect.
Checks: the hook's stock bytes, no swilib poison (0xDEAD0nnn: not in the library / library-added code),
no static RAM (linker scripts), only expected relocations, our dynamic LGP ids are not firmware literals,
nothing overlaps the VKPs that must stay installable next to it."""
import glob, os, re, struct, subprocess, sys

sys.path.insert(0, os.path.dirname(__file__))
import vkp

bdir, flash, FW, VARIANT = sys.argv[1:5]
fw = open(flash, 'rb').read()
B = 0xA0000000
here = os.path.dirname(os.path.abspath(__file__))
root = os.path.normpath(os.path.join(here, '..', '..', '..'))  # el71-native/netfw/tools -> builds
A = {m.group(1): int(m.group(2), 16) for m in re.finditer(r'^#define\s+(\w+)\s+0x([0-9A-Fa-f]+)u?\b',
     open(os.path.join(here, '..', 'src', 'fw', FW + '.h')).read(), re.M)}
SUFFIX = '_RAM' if VARIANT == 'ram' else ''
MUST = {
    'EL71v45': ['bt-pan-release/patches/el71/bt-pan-mtu.vkp',
                'bt-pan-release/patches/el71/library-el71-sw45-extended.vkp', 'elftab/build/elftab_EL71v45.vkp',
                'elfkey/build/elfkey_EL71v45.vkp', 'ElfPack-24_01_2026-v3_3_2.vkp',
                ],
    'E71v45': ['bt-pan-release/patches/e71/bt-pan-mtu_E71v45.vkp',
               'bt-pan-release/patches/e71/library-e71-sw45-extended.vkp'],
    'S75v52': ['release-s75/bt-pan-mtu_S75v52.vkp', 'release-s75/library-s75-sw52-extended.vkp',
               'patches/patches/S75v52/10744-ElfPack-24_01_2026-v3_3_2.vkp'],
}[FW]


def rd(a, n):
    return fw[a - B:a - B + n]


def w32(v):
    return struct.pack('<I', v)


def syms_of(elf):
    s = {}
    for l in subprocess.check_output(['arm-none-eabi-readelf', '-sW', elf], text=True).splitlines():
        p = l.split()
        if len(p) >= 8 and p[3] in ('FUNC', 'OBJECT', 'NOTYPE') and p[7] not in ('$a', '$t', '$d'):
            s[p[7]] = int(p[1], 16)          # Thumb functions keep bit 0
    return s


def text_of(elf, name):
    out = os.path.join(bdir, name)
    subprocess.check_call(['arm-none-eabi-objcopy', '-O', 'binary', '-j', '.text', elf, out])
    return bytearray(open(out, 'rb').read())


def poison(data, what):
    for o in range(0, len(data) - 3, 2):
        v = struct.unpack_from('<I', data, o)[0]
        if v & 0xFFFFF000 == 0xDEAD0000:
            sys.exit('%s calls swilib %03X: not in the library or library-added code (at +%X)' % (what, v & 0xFFF, o))


fe, ie = os.path.join(bdir, 'flash.elf'), os.path.join(bdir, 'img.elf')
fsyms, isyms = syms_of(fe), syms_of(ie)
fcode, icode = text_of(fe, 'flash.bin'), text_of(ie, 'img.bin')
base = A['FW_CODE_BASE']
assert fsyms['idle_msg'] == base | 1, 'idle_msg must be first and Thumb: %X' % fsyms['idle_msg']
poison(fcode, 'flash part')
poison(icode, 'session image')
img_at = (base + len(fcode) + 31) & ~31
res_size, sess_size = struct.unpack_from('<II', fcode, fsyms['bt_pan_sizes'] - base)

# relocations of the image (only the RAM variant uses them; both must be clean)
PCREL = {'R_ARM_THM_CALL', 'R_ARM_THM_JUMP24', 'R_ARM_THM_JUMP11', 'R_ARM_THM_JUMP8', 'R_ARM_THM_JUMP19',
         'R_ARM_THM_PC8', 'R_ARM_THM_PC12', 'R_ARM_CALL', 'R_ARM_JUMP24', 'R_ARM_REL32', 'R_ARM_PREL31',
         'R_ARM_V4BX', 'R_ARM_THM_ALU_PREL_11_0'}
ibase = isyms['img_hdr']
rel, sect = [], None
for l in subprocess.check_output(['arm-none-eabi-readelf', '-rW', ie], text=True).splitlines():
    if l.startswith('Relocation section'):
        sect = l.split("'")[1]
        continue
    p = l.split()
    if sect != '.rel.text' or len(p) < 3 or not p[0][:1].isalnum() or p[0] == 'Offset':
        continue
    off, typ = int(p[0], 16) - ibase, p[2]
    if typ == 'R_ARM_ABS32':
        v = struct.unpack_from('<I', icode, off)[0]
        if ibase <= v < ibase + len(icode):
            assert off % 4 == 0, 'unaligned ABS32 at +%X' % off
            rel.append(off // 4)
        elif not 0xA0000000 <= v < 0xA2000000:
            sys.exit('ABS32 at +%X points neither into the image nor into flash: %08X' % (off, v))
    elif typ not in PCREL:
        sys.exit('unexpected relocation %s at +%X' % (typ, off))
rel = sorted(set(rel))

if VARIANT == 'xip':
    assert ibase == img_at, 'image linked at %X, expected %X' % (ibase, img_at)
    tail = icode
    desc = (ibase, 0, 0, 0)
    ram_img = 0
else:
    assert ibase == 0, 'RAM image must be linked at 0'
    tab_at = (img_at + len(icode) + 3) & ~3
    tail = icode + b'\xff' * (tab_at - img_at - len(icode)) + b''.join(struct.pack('<H', x) for x in rel)
    desc = (img_at, len(icode), tab_at, len(rel))
    ram_img = len(icode) + 32
code = bytearray(fcode) + b'\xff' * (img_at - base - len(fcode)) + tail
o = fsyms['img_desc'] - base
assert code[o:o + 16] == b'\xff' * 16, 'img_desc'
struct.pack_into('<4I', code, o, *desc)
assert len(code) <= 0x10000, len(code)
assert rd(base, 0x10000) == b'\xff' * 0x10000, '%X-%X not free in the dump' % (base, base + 0xFFFF)

hooks = [
    # (address, old, new, comment)
    (A['FW_IDLE_DESC'], w32(A['FW_IDLE_ONMSG']), w32(fsyms['idle_msg']),
     'idle CSM_DESC %X onMessage %X -> idle_msg: sets up once per boot, then the idle CSM gets a RAM copy of the '
     'descriptor with the stock onMessage' % (A['FW_IDLE_DESC'], A['FW_IDLE_ONMSG'])),
]
for a, old, new, c in hooks:
    assert rd(a, len(old)) == old, 'stock bytes differ at %X' % a

# our dynamic LGP ids must not be literals in the firmware
for i in range(8):
    v = w32(0x7FFFD0A0 + i)
    j = fw.find(v)
    while j >= 0:
        assert j & 3, 'LGP id %X is a firmware literal at %X' % (0x7FFFD0A0 + i, B + j)
        j = fw.find(v, j + 1)

# overlaps
ours = [(a, a + len(n)) for a, o, n, c in hooks] + [(base, base + len(code))]
others = sorted(glob.glob(os.path.join(root, 'patches/patches/%s/*.vkp' % FW)))
bad = []
for f in [os.path.join(root, m) for m in MUST] + others:
    try:
        rs = vkp.ranges(f)
    except Exception:
        assert f not in [os.path.join(root, m) for m in MUST] or 'menuext' in f, 'cannot read ' + f
        continue
    for a, b in rs:
        for x, y in ours:
            if a < y and x < b:
                bad.append((os.path.relpath(f, root), a, b, x))
for f, a, b, x in bad:
    print('overlap: %s %X-%X with ours at %X' % (f, a, b, x))
assert not [b for b in bad if b[0] in MUST], 'overlaps a VKP that must stay installable'


def lines(data, at, old=None, notes=None):
    r = []
    for k in range(0, len(data), 16):
        for c in (notes or {}).get(at + k, []):
            r.append('; ' + c)
        o = '' if old is None else old[k:k + 16].hex().upper() + ' '
        r.append('%07X: %s%s' % (at - B + k, o, data[k:k + 16].hex().upper()))
    return r


# what each source module does: comments in the code part of the VKP
MODULES = {
    'main': 'main.c: idle hook (setup once per boot), settings file, Connect/Disconnect, BTPAN process and '
            'session block, keeper timer (auto-connect, reconnect)',
    'ui': 'ui.c: menus via menuext: "BT internet" in Bluetooth settings, "Use for internet" in Known devices',
    'pan_lman': 'pan_lman.c: phone apps (browser, Java, elfs) go online over PAN: LMAN/ENIP hooks, NAP context',
    'libc': 'libc.c: memset/memcpy for compiler-generated copies',
    'sync': 'sync.S: cache sync for the heap copy of the session code (_RAM variant)',
    'sess': 'sess.c: session logic: connect, RX watchdog, teardown',
    'bt_panu': 'bt_panu.c: Bluetooth side: L2CAP channel to the PC (SDev app 0x0F), BNEP setup, send/receive',
    'bnep': 'bnep.c: BNEP frames (Ethernet over Bluetooth): parse and build headers',
    'arp': 'arp.c: ARP answers and requests',
    'dhcp': 'dhcp.c: DHCP client: get the IP address from the PC',
    'bt_pan_netif': 'bt_pan_netif.c: the IP interface for the phone network stack (ENIP driver): packets '
                    'between ENIP and BNEP',
}


def map_notes(mapfile, shift, notes, title=None):
    """one comment per run of sections from the same module: what it does + its functions"""
    secs, pend, on = [], None, False
    for l in open(mapfile):
        if l.startswith('Linker script and memory map'):
            on = True
        if not on:
            continue
        m = re.match(r'^ (\.(?:text|rodata)\S*)\s*$', l)
        if m:
            pend = m.group(1)
            continue
        m = re.match(r'^ (\.(?:text|rodata)\S*)?\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)\s+(\S+\.o)\s*$', l)
        if m and (m.group(1) or pend):
            name, a, n, f = m.group(1) or pend, int(m.group(2), 16), int(m.group(3), 16), m.group(4)
            if n:
                secs.append((a + shift, n, os.path.splitext(os.path.basename(f))[0], name))
        pend = None
    secs.sort()
    runs = []
    for a, n, mod, name in secs:
        fn = name.split('.', 2)[2] if name.count('.') >= 2 and name.startswith('.text.') else None
        if runs and runs[-1][1] == mod:
            runs[-1][2].append(fn) if fn else None
        else:
            runs.append([a, mod, [fn] if fn else [], name.startswith('.rodata')])
    first = True
    for a, mod, fns, ro in runs:
        k = a & ~15
        c = []
        if first and title:
            c.append(title)
        first = False
        d = MODULES.get(mod, mod)
        c.append('%08X %s%s' % (a, d, ' (data)' if ro and not fns else ''))
        fns = [x for x in fns if x]
        while fns:
            c.append('    ' + ', '.join(fns[:6]))
            fns = fns[6:]
        notes.setdefault(k, []).extend(c)


what = ('session code copied to the heap on Connect (%d bytes), freed after the teardown' % ram_img
        if VARIANT == 'ram' else 'all code runs from flash')
head = [';' + FW, ';netfw (el71-native): the firmware\'s own TCP/IP over the runner\'s host network (bt-pan-fw copy, IP path only)',
        ';Version: 3.0-hostnet', '/*',
        'No menus: no menuext, no Bluetooth items. Comes up by itself ~10 s after the idle screen; the browser',
        'asks its usual "GPRS: Go online?". btnet hooks (browser/elfs/Java online) are included (same bytes as',
        '1_btnet). Only for el71-native (runner hostnet.c); not for a real phone.',
        'Code: %08X-%08X (%d bytes; %s).' % (base, base + len(code) - 1, len(code), what),
        'RAM: %d bytes resident from the first idle message after boot; %d bytes session block while connected.'
        % (res_size + 8, sess_size + 8),
        '*/', '']
# menuext is part of this patch (user 2026-11-17: no separate menuext patch). Same bytes at the same addresses
# as menuext's own VKP, so its API (menuext.h, A1AB0000) stays where other patches/elfs look for it.
MX_DIR = os.path.join(root, 'menuext', 'build', FW)


def mx_body(name):
    t = open(os.path.join(MX_DIR, name), encoding='cp1251').read().replace('\r\n', '\n').split('\n')
    return t[t.index('*/') + 1:]


# btnet (browser/LMAN hooks, user 2026-11-19: into this patch too): its VKP is UTF-8 "ADDR: OLD NEW ; comment";
# body = after its header (up to ";Version" and the ";" after it); remove = OLD and NEW swapped.
BTNET = {'EL71v45': 'bt-pan-release/patches/el71/btnet_EL71v45.vkp',
         'E71v45': 'bt-pan-release/patches/e71/btnet_E71v45.vkp',
         'S75v52': 'release-s75/btnet_S75v52.vkp'}.get(FW)


def btnet_body():
    t = open(os.path.join(root, BTNET), encoding='utf-8').read().replace('\r\n', '\n').split('\n')
    k = next(i for i, l in enumerate(t) if l.startswith(';Version')) + 1
    while k < len(t) and t[k].strip() == ';':
        k += 1
    # comments in English only, so the VKP is plain ASCII (the btnet source has Russian ones)
    en = {';Подготовка соединения LMAN через эльф-мост': ';LMAN connection set-up through the bridge',
          ';Разрешение сети для WAP-браузера при готовом BT-мосте': ';network allowed for the WAP browser when the BT bridge is up',
          ';Доступность GPRS-профиля WSP через Bluetooth без регистрации в сотовой сети':
          ';WSP GPRS profile available over Bluetooth without a cellular network',
          # the E71 port's btnet
          ';Доступность GPRS-профилей WSP через Bluetooth': ';WSP GPRS profiles available over Bluetooth',
          ';Разрешить WAP-браузеру работу без сотовой сети': ';WAP browser allowed without a cellular network',
          ';Подготовить виртуальный контекст LMAN перед подключением': ';virtual LMAN context set-up before connecting'}
    r = []
    for l in t[k:]:
        if not l.strip():
            continue
        l = en.get(l, l)
        if re.match(r'^[0-9A-F]+:', l) and not l.isascii():
            l = l.split(';')[0].rstrip()
        assert l.isascii(), 'non-ASCII btnet line: ' + l
        r.append(l)
    return r


def btnet_remove():
    r = []
    for l in btnet_body():
        m = re.match(r'^([0-9A-F]+):\s*([0-9A-F]+)\s+([0-9A-F]+)(.*)$', l)
        r.append('%s: %s %s' % (m.group(1), m.group(3), m.group(2)) if m else l)
    return r


if BTNET:
    # pan_lman.c hooks_patch_state() recognises the three dispatchers by their first two words
    body = '\n'.join(btnet_body())
    for at, w1 in (('015BFC00', '98009FE5'), ('015BFE00', 'B4009FE5'), ('015BF800', 'DC009FE5')):
        assert re.search(r'^%s:\s*F{32}\s+7F402DE9%s' % (at, w1), body, re.M), 'btnet dispatcher %s differs' % at

bundle = []   # el71-native (user 2026-12-07): no menuext, no menus
if BTNET:
    bundle.append(('btnet', os.path.join(root, BTNET)))
seen = list(ours)
for nm, f in bundle:
    for a, b in vkp.ranges(f):
        for x, y in seen:
            assert not (a < y and x < b), '%s %X-%X overlaps %X-%X' % (nm, a, b, x, y)
    seen += [tuple(r) for r in vkp.ranges(f)]
v = list(head)
if BTNET:
    v += ['; ==== btnet (built in): built-in browser and elfs online (WSP/LMAN hooks) ===='] + \
         btnet_body() + ['']
v += ['; ==== bt-pan-fw ====', '']
for a, old, new, c in hooks:
    v += ['; ' + c] + lines(new, a, old)
notes = {}
map_notes(os.path.join(bdir, 'flash.map'), 0, notes, 'flash part (always in flash)')
map_notes(os.path.join(bdir, 'img.map'), img_at - ibase, notes,
          'session image (%s)' % ('copied to the heap on Connect' if VARIANT == 'ram' else 'runs from flash'))
o = fsyms['img_desc']
notes.setdefault(o & ~15, []).append('%08X img_desc: where the session image is (+ relocation table, _RAM)' % o)
if VARIANT == 'ram':
    notes.setdefault(tab_at & ~15, []).append('%08X relocation table of the session image (u16 word indexes)' % tab_at)
v += ['', '; code', '#pragma enable old_equal_ff'] + lines(code, base, notes=notes) + ['#pragma disable old_equal_ff', '']
name = 'bt-pan-fw_%s%s.vkp' % (FW, SUFFIX)
open(os.path.join(bdir, name), 'w', encoding='cp1251', newline='\r\n').write('\n'.join(v))

r = [';' + FW, ';bt-pan-fw%s: removal (stock bytes at the hooks + FF over the code)' % SUFFIX, '/*',
     'For when V_Klay cannot undo bt-pan-fw. Apply only, never undo this one.', '*/', '']
if BTNET:
    r += ['; btnet (built in)'] + btnet_remove() + ['']
r += ['; bt-pan-fw']
for a, old, new, c in hooks:
    r += lines(old, a, new)
r += ['']
r += ['%07X: %s %s' % (base - B + k, code[k:k + 16].hex().upper(), 'FF' * len(code[k:k + 16]))
      for k in range(0, len(code), 16)]
r += ['']
open(os.path.join(bdir, 'bt-pan-fw_remove_%s%s.vkp' % (FW, SUFFIX)), 'w', encoding='cp1251',
     newline='\r\n').write('\n'.join(r))
print('bt-pan-fw %s %s: code %08X-%08X (%d bytes: flash part %d, image %d at %08X), %d ABS32 in the image; '
      'RAM resident %d, session %d%s' % (FW, VARIANT, base, base + len(code) - 1, len(code), len(fcode), len(icode),
                                         img_at, len(rel), res_size, sess_size,
                                         ', image copy %d' % ram_img if ram_img else ''))
