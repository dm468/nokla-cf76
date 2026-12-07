import struct,sys
img=open(sys.argv[2],'rb').read()
code=open('nokla.bin','rb').read()
B=0xA0000000
CODE=0xA1ABFE00
sym={l.split()[2]:int(l.split()[0],16) for l in open('nokla.sym')}
ptrs=[(0xA0C3906C,0xA09AE755,'cgmi_exec','AT+CGMI'),
      (0xA0C3907C,0xA09AE7C1,'cgmm_exec','AT+CGMM'),
      (0xA0C7AE6C,0xA0B06E1F,'gmi','AT+GMI'),
      (0xA0C7A770,0xA0B06E1F,'gmi','AT+FMFR?'),
      (0xA0C604B4,0xA0A38F65,'ati','ATI (ATI9 lines)'),
      (0xA087606C,0xA06FE61F,'product','About phone -> Product')]
o=[]
o.append(';EL71v45')
o.append(';NOKLA CF76 (el71-native): manufacturer "NOKLA" / model "CF76" where the user sees them')
o.append(';Version: 1.0')
o.append('/*')
o.append('Shown: *#06# -> About phone -> Product; greeting at switch-on (factory text, if no own greeting is set);\nAT+CGMI, AT+CGMM, AT+GMI, AT+FMFR?, ATI9 over the data cable.')
o.append('NOT changed (logic): Get_Phone_Info table A0081084/A008108C (swilib 0x1D5: elfs, Java')
o.append('microedition.platform "SIE-EL71/45", browser/MMS User-Agent, SyncML/OBEX device info, Bluetooth),')
o.append('A003E000/A008FC70 info blocks (flash mode / V_Klay "I" answer), BT name. Code: A1ABFE00-A1ABFF03 + A066CB90-A066CBF7, flash only.')
o.append('Only for el71-native (source: patches/nokla/ nokla.S, greet.S, mkvkp.py); revert = remove the line from patches/vkp.list.')
o.append('*/')
o.append(';--- handler table pointers')
for a,old,s,what in ptrs:
    cur=struct.unpack_from('<I',img,a-B)[0]; assert cur==old,(hex(a),hex(cur))
    new=sym[s]|1
    o.append(';%s' % what)
    o.append('%08X: %s %s' % (a-B, struct.pack('<I',old).hex().upper(), struct.pack('<I',new).hex().upper()))
o.append(';--- greeting getter A066CB90 rewritten in place (factory text -> greet, A1ABFE..)')
g=open('greet.bin','rb').read(); GA=0xA066CB90
for i in range(0,len(g),16):
    c=g[i:i+16]; old=img[GA-B+i:GA-B+i+len(c)]
    o.append('%08X: %s %s' % (GA-B+i, old.hex().upper(), c.hex().upper()))
o.append(';--- code + strings')
assert img[CODE-B:CODE-B+len(code)]==b'\xff'*len(code)
for i in range(0,len(code),16):
    c=code[i:i+16]
    o.append('%08X: %s %s' % (CODE-B+i, ('FF'*len(c)), c.hex().upper()))
open(sys.argv[1],'w',newline='\r\n').write('\n'.join(o)+'\n')
