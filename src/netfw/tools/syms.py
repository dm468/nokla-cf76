#!/usr/bin/env python3
"""syms.py base <flash.elf> xip|ram : the session image's link address
   syms.py defsyms <flash.elf>     : -Wl,--defsym for the flash-part functions the image calls"""
import subprocess, sys

IMPORTS = ('pan_lman_up', 'pan_lman_down', 'app_subproc', 'pan_log')
cmd, elf = sys.argv[1:3]
syms, end = {}, 0
for l in subprocess.check_output(['arm-none-eabi-nm', elf], text=True).splitlines():
    p = l.split()
    if len(p) == 3:
        syms[p[2]] = int(p[0], 16)
for l in subprocess.check_output(['arm-none-eabi-objdump', '-h', elf], text=True).splitlines():
    p = l.split()
    if len(p) > 6 and p[1] == '.text':
        end = int(p[3], 16) + int(p[2], 16)
if cmd == 'base':
    print('0x%X' % (((end + 31) & ~31) if sys.argv[3] == 'xip' else 0))
else:
    # Thumb functions: nm prints the address without bit 0
    print(' '.join('-Wl,--defsym=%s=0x%X' % (s, syms[s] | 1) for s in IMPORTS if s in syms))
