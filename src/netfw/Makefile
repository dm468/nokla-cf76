# bt-pan-fw: bt-pan built into the firmware (no ElfPack, no elf, no function library at runtime).
# make [FW=EL71v45|E71v45|S75v52] [VARIANT=xip|ram] [EXTRA=-DPAN_EMU_TEST]; make log = debug build (PAN_LOG)
#   xip (default): build/<FW>/bt-pan-fw_<FW>.vkp         - all code runs from flash
#   ram:           build/<FW>-ram/bt-pan-fw_<FW>_RAM.vkp - the session code is copied to the heap on Connect
# make release: release/ (EL71v45, + the _RAM variant); make release-e71: release-e71/ (E71v45, + the _LOG
# debug variant; not tested on a phone); make release-s75: release-s75/ (S75v52, + _LOG; not tested on a phone).
# See README.md.
FW      ?= EL71v45
VARIANT ?= xip
SDK     = ../../1_release/sdk
FLASH   = ../../flashes/$(FW).bin
LIBVKP_EL71v45 = ../../bt-pan-release/patches/el71/library-el71-sw45-extended.vkp
LIBVKP_E71v45  = ../../bt-pan-release/patches/e71/library-e71-sw45-extended.vkp
LIBVKP_S75v52  = ../../release-s75/library-s75-sw52-extended.vkp
LIBVKP  = $(LIBVKP_$(FW))
BTNET_EL71v45 = ../../bt-pan-release/patches/el71/btnet_EL71v45.vkp
BTNET_E71v45  = ../../bt-pan-release/patches/e71/btnet_E71v45.vkp
BTNET_S75v52  = ../../release-s75/btnet_S75v52.vkp
FWDEF_E71v45 = -DFW_E71V45
FWDEF_S75v52 = -DFW_S75V52
# S75 is NewSGOLD without ELKA (132x176): no -DELKA there
ELKA    = $(if $(filter S75v52,$(FW)),,-DELKA)
VDEF_ram = -DIMG_RAM
SUFFIX_ram = _RAM
B       = build/$(FW)$(if $(filter ram,$(VARIANT)),-ram)
VKP     = $(B)/bt-pan-fw_$(FW)$(SUFFIX_$(VARIANT)).vkp
CODE_BASE := $(shell sed -n 's/^\#define FW_CODE_BASE \(0x[0-9A-Fa-f]*\)u.*/\1/p' src/fw/$(FW).h)
CC      = arm-none-eabi-gcc
INC     = -I../../menuext -Isrc -Isrc/core -I$(B) -I$(SDK)/include -I$(SDK)/swilib/include -I$(SDK)/libgcc/include \
          -I$(SDK)/dietlibc/include
DEFS    = $(ELKA) -DHOSTNET -DBT_PAN_USE_DHCP=0 -DNEWSGOLD -DSWILIB_MODERN -D__NO_LIBC -DBT_PAN_FW=1 $(FWDEF_$(FW)) $(VDEF_$(VARIANT)) $(EXTRA)
COMMON  = -mcpu=arm926ej-s -mlittle-endian -msoft-float -fshort-wchar -fno-builtin -nostdlib -nostdinc \
          -ffreestanding -fno-common -ffunction-sections -fdata-sections -Os -finput-charset=utf-8 \
          -Wall -Werror -Wno-error=unused-function -Wno-unused-function -std=gnu11 \
          $(INC) $(DEFS)
CFLAGS  = $(COMMON) -mthumb -mthumb-interwork -include src/fwglue.h

ifeq ($(LIBVKP),)
$(error FW must be EL71v45, E71v45 or S75v52)
endif

# flash part (always in flash) and the session image (flash or heap); both Thumb, no static RAM
FLASH_SRC = src/main.c src/core/pan_lman.c   # el71-native: no ui.c (no menus at all)
IMG_SRC   = src/sess.c $(addprefix src/core/,hostlink.c bnep.c arp.c dhcp.c bt_pan_netif.c)
FLASH_OBJ = $(patsubst src/%.c,$(B)/f/%.o,$(FLASH_SRC)) $(B)/f/libc.o $(B)/f/sync.o
IMG_OBJ   = $(patsubst src/%.c,$(B)/i/%.o,$(IMG_SRC)) $(B)/i/libc.o
HDRS      = $(wildcard src/*.h src/core/*.h src/fw/*.h) ../../menuext/menuext.h ../../menuext/mx_fw.h $(B)/fw_swi.h

all: $(VKP)

$(B)/fw_swi.h: tools/gen_swi.py $(LIBVKP)
	@mkdir -p $(B)
	python3 tools/gen_swi.py $(LIBVKP) $(FLASH) $@

$(B)/f/libc.o $(B)/i/libc.o: src/libc.c
	@mkdir -p $(dir $@)
	$(CC) $(COMMON) -mthumb -mthumb-interwork -c $< -o $@

$(B)/f/sync.o: src/sync.S
	@mkdir -p $(dir $@)
	$(CC) $(COMMON) -c $< -o $@

$(B)/f/%.o: src/%.c $(HDRS)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(B)/i/%.o: src/%.c $(HDRS)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(B)/flash.elf: $(FLASH_OBJ) src/flash.ld
	$(CC) $(COMMON) -mthumb -T src/flash.ld -Wl,--defsym=CODE_BASE=$(CODE_BASE) -Wl,--gc-sections \
		-Wl,-Map=$(B)/flash.map -o $@ $(FLASH_OBJ) -lgcc
	arm-none-eabi-size -A $@ | grep -E '^\.(text|data|bss)'

$(B)/img.elf: $(IMG_OBJ) $(B)/flash.elf src/img.ld tools/syms.py
	$(CC) $(COMMON) -mthumb -T src/img.ld -Wl,--defsym=IMG_BASE=$$(python3 tools/syms.py base $(B)/flash.elf $(VARIANT)) \
		$$(python3 tools/syms.py defsyms $(B)/flash.elf) -Wl,--gc-sections -Wl,--emit-relocs \
		-Wl,-Map=$(B)/img.map -o $@ $(IMG_OBJ) -lgcc
	arm-none-eabi-size -A $@ | grep -E '^\.(text|data|bss)'

MXVKP = ../../menuext/build/$(FW)/menuext_$(FW).vkp
$(MXVKP):
	$(MAKE) -C ../menuext FW=$(FW)

$(VKP): $(MXVKP) $(BTNET_$(FW)) $(B)/flash.elf $(B)/img.elf tools/mkvkp.py src/fw/$(FW).h
	python3 tools/mkvkp.py $(B) $(FLASH) $(FW) $(VARIANT)

clean:
	rm -r -f build
.PHONY: all clean release release-e71 release-s75 log

# debug build: lines to 4:\btpan.log (0:\btpan.log without a card), PLOG in the sources
log:
	$(MAKE) FW=$(FW) B=build/$(FW)-log EXTRA=-DPAN_LOG

# release folders: the full patches in install order (+ remove VKPs). EL71v45 also gets the _RAM variant.
release:
	$(MAKE) -C ../menuext FW=EL71v45
	$(MAKE) FW=EL71v45
	$(MAKE) FW=EL71v45 VARIANT=ram
	@mkdir -p release
	rm -f release/1_btnet_EL71v45.vkp release/2_menuext_EL71v45.vkp release/menuext_remove_EL71v45.vkp
	cp ../../bt-pan-release/patches/el71/bt-pan-mtu.vkp release/0_bt-pan-mtu.vkp

	cp build/EL71v45/bt-pan-fw_EL71v45.vkp release/3_bt-pan-fw_EL71v45.vkp
	cp build/EL71v45-ram/bt-pan-fw_EL71v45_RAM.vkp release/3_bt-pan-fw_EL71v45_RAM.vkp
	cp build/EL71v45/bt-pan-fw_remove_EL71v45.vkp release/bt-pan-fw_remove_EL71v45.vkp
	cp build/EL71v45-ram/bt-pan-fw_remove_EL71v45_RAM.vkp release/bt-pan-fw_remove_EL71v45_RAM.vkp

# E71v45 (port from EL71, verified only by build checks): 0_ mtu + 3_ patch + remove, and the _LOG debug build
release-e71:
	$(MAKE) -C ../menuext FW=E71v45
	$(MAKE) FW=E71v45
	$(MAKE) FW=E71v45 log
	@mkdir -p release-e71
	cp ../../bt-pan-release/patches/e71/bt-pan-mtu_E71v45.vkp release-e71/0_bt-pan-mtu_E71v45.vkp
	cp build/E71v45/bt-pan-fw_E71v45.vkp release-e71/3_bt-pan-fw_E71v45.vkp
	cp build/E71v45/bt-pan-fw_remove_E71v45.vkp release-e71/bt-pan-fw_remove_E71v45.vkp
	cp build/E71v45-log/bt-pan-fw_E71v45.vkp release-e71/3_bt-pan-fw_E71v45_LOG.vkp
	cp build/E71v45-log/bt-pan-fw_remove_E71v45.vkp release-e71/bt-pan-fw_remove_E71v45_LOG.vkp

# S75v52 (port from EL71, verified by build checks and unicorn tests only): 0_ mtu + 3_ patch + remove, and _LOG
release-s75:
	$(MAKE) -C ../menuext FW=S75v52
	$(MAKE) FW=S75v52
	$(MAKE) FW=S75v52 log
	@mkdir -p release-s75
	cp ../../release-s75/bt-pan-mtu_S75v52.vkp release-s75/0_bt-pan-mtu_S75v52.vkp
	cp build/S75v52/bt-pan-fw_S75v52.vkp release-s75/3_bt-pan-fw_S75v52.vkp
	cp build/S75v52/bt-pan-fw_remove_S75v52.vkp release-s75/bt-pan-fw_remove_S75v52.vkp
	cp build/S75v52-log/bt-pan-fw_S75v52.vkp release-s75/3_bt-pan-fw_S75v52_LOG.vkp
	cp build/S75v52-log/bt-pan-fw_remove_S75v52.vkp release-s75/bt-pan-fw_remove_S75v52_LOG.vkp
