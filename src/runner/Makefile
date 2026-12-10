# el71-native runner.  Cross build (DESIGN §6.1); new src/*.c, src/*.S, src/dev/*.c, tests/*.c are picked up
# automatically.  Use at most -j4.
#   make            -> el71run
#   make test       -> el71test, run under qemu-arm with MemoryMax (see tests/test.h for adding tests)
#   make run IMAGE=... ARGS=...  -> one short qemu-arm run with memory limit and timeout
CROSS   ?= arm-linux-gnueabihf-
CC      := $(CROSS)gcc
ARCH    := -marm -march=armv7-a -mfpu=vfpv3-d16
CFLAGS  ?= -O2 -g
CFLAGS  += $(ARCH) -std=gnu11 -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers \
           -fno-strict-aliasing -Iinclude -MMD -MP
ASFLAGS := $(ARCH) -g -Iinclude -MMD -MP
LDFLAGS := -static -Wl,-Ttext-segment=0x10000000
QEMU    ?= qemu-arm
LIMIT   := systemd-run --user --scope -q -p MemoryMax=1500M
TIMEOUT ?= 60

SRC      := $(wildcard src/*.c src/*.S src/dev/*.c src/dev/*.S src/dsplle/*.c src/dsplle/*.S src/gsm/*.c)
OBJ      := $(patsubst src/%,build/%.o,$(SRC))
CORE_OBJ := $(filter-out build/main.c.o,$(OBJ))
TSRC     := $(wildcard tests/*.c tests/*.S)
TOBJ     := $(patsubst tests/%,build/tests/%.o,$(TSRC))

all: el71run evinj el71d

include third_party/opencore-amrnb/amrnb.mk
include third_party/bearssl/bearssl.mk

el71run: $(OBJ) $(AMRNB_LIB) $(BEARSSL_LIB)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

el71test: $(CORE_OBJ) $(TOBJ) $(AMRNB_LIB) $(BEARSSL_LIB)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

build/%.c.o: src/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c -o $@ $<

# --dsp=lle Teak interpreter: Thumb-2 + O3 is ~20 % faster on the A53 (bench, 2026-12-07)
# GSM side (SIM card core from qemu pmb887x-emu hw/smartcard, via gsmnet/vsim; modem bridge): qemu-style headers
build/gsm/%.c.o: CFLAGS += -Isrc/gsm/compat -Isrc/gsm
build/dsplle/teak_interp.c.o: CFLAGS += -O3 -mthumb -fno-stack-protector
# DSP peripherals (--dsp=lle): hardware udiv (ARMv7VE: Cortex-A53 / qemu-arm) for the I2S/AFE clock arithmetic
build/dsplle/p_i2s.c.o build/dsplle/p_afe.c.o build/dsplle/peripheral.c.o build/dsplle/runtime.c.o: CFLAGS += -march=armv7ve -O3

build/%.S.o: src/%.S
	@mkdir -p $(dir $@)
	$(CC) $(ASFLAGS) -c -o $@ $<

build/tests/%.c.o: tests/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -Itests -c -o $@ $<

build/tests/%.S.o: tests/%.S
	@mkdir -p $(dir $@)
	$(CC) $(ASFLAGS) -c -o $@ $<

test: el71test
	$(LIMIT) timeout $(TIMEOUT) $(QEMU) ./el71test $(TESTS)

IMAGE ?= ../../fwsrc/emu/el71-emu.bin
run: el71run
	$(LIMIT) timeout $(TIMEOUT) $(QEMU) ./el71run --image $(IMAGE) --headless $(ARGS)

clean:
	rm -rf build el71run el71test evinj el71d

.PHONY: all test run clean
-include $(OBJ:.o=.d) $(TOBJ:.o=.d)

# M2-T5 phone test injector (uinput device "el71n-inject"), pushed by tools/run-phone.sh
evinj: ../tools/phone/evinj.c
	$(CC) -O2 -Wall -static $(ARCH) -o $@ $<

# M2-L launcher helper daemon (127.0.0.1:5471, KaiOS app "EL71" -> el71.sh start), pushed by tools/el71-phone.sh
el71d: ../tools/phone/el71d.c
	$(CC) -O2 -Wall -Wextra -static $(ARCH) -o $@ $<

# host MIDI synthesizer: TinySoundFont (third-party single header, float code; its own warnings are not ours)
build/dev/midi_synth.c.o: CFLAGS += -O3 -w
