# BearSSL 0.6 subset (MIT, LICENSE.txt here; files copied unchanged from browser/third_party/bearssl) for the runner
# services' compute primitives (dev/rsvc_cpu.c): SHA-256, ChaCha20-Poly1305, AES-GCM (constant-time aes_ct +
# ghash_ctmul32), X25519 (ec_c25519_m31), ECDSA P-256 verify (ec_p256_m31 + ecdsa_i31_vrfy_raw).
# Included from runner/Makefile -> build/libbearssl.a
BEARSSL  := third_party/bearssl
BEARSSL_CFLAGS := -O2 $(ARCH) -std=gnu99 -w -I$(BEARSSL)/inc -I$(BEARSSL)/src
BEARSSL_SRC := $(wildcard $(BEARSSL)/src/*/*.c)
BEARSSL_OBJ := $(patsubst $(BEARSSL)/src/%.c,build/bearssl/%.o,$(BEARSSL_SRC))
BEARSSL_LIB := build/libbearssl.a

build/bearssl/%.o: $(BEARSSL)/src/%.c
	@mkdir -p $(dir $@)
	@$(CC) $(BEARSSL_CFLAGS) -c -o $@ $<

$(BEARSSL_LIB): $(BEARSSL_OBJ)
	$(CROSS)ar rcs $@ $^

build/dev/rsvc_cpu.c.o: CFLAGS += -I$(BEARSSL)/inc
# gamepad pairing (btpad_smp.c): P-256 ECDH with ec_p256_m31
build/btpad_smp.c.o: CFLAGS += -I$(BEARSSL)/inc
