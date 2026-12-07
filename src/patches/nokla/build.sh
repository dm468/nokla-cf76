#!/bin/sh
# build.sh IMAGE: rebuild ../nokla_EL71v45.vkp from nokla.S + greet.S. IMAGE = an mkimage output built WITHOUT the
# nokla VKP (only to check the old bytes / FF), e.g. tools/mkimage.py --vkp <list without nokla> --out-dir DIR.
set -e
cd "$(dirname "$0")"; T=$(mktemp -d)
arm-none-eabi-as -o $T/n.o nokla.S && arm-none-eabi-ld -Ttext=0xA1ABFE00 -o $T/n.elf $T/n.o
arm-none-eabi-objcopy -O binary $T/n.elf $T/nokla.bin; arm-none-eabi-nm $T/n.elf | grep -v " T \|_stack" > $T/nokla.sym
G=$(awk '$3=="greet"{print $1}' $T/nokla.sym)
arm-none-eabi-as --defsym NOKLA_GREET=$(printf "0x%X" $((0x$G+1))) -o $T/g.o greet.S
arm-none-eabi-ld -Ttext=0xA066CB90 -o $T/g.elf $T/g.o && arm-none-eabi-objcopy -O binary $T/g.elf $T/greet.bin
D=$(pwd); (cd $T && python3 "$D/mkvkp.py" "$D/../nokla_EL71v45.vkp" "$1"); rm -rf $T
