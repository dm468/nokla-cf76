/* dsp_compat.h — minimal QEMU/glib shims for the pmb887x-emu DSP LLE sources copied into el71-native
 * (runner/src/dsplle/, see LICENSE-NOTE there: the copied files are GPL-2.0-or-later, from pmb887x-emu-web qemu
 * 133f91266b, hw/arm/pmb887x/dsp/).  No QEMU APIs: atomics are GCC builtins, allocation is calloc, debug channels
 * are no-ops, audio sinks are implemented by dev/dsp_lle.c (dsplle_i2s_tx_write / dsplle_audio_line_write). */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <inttypes.h>
#include <assert.h>

/* ---- misc macros */
#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif
#ifndef MAX
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#endif
#ifndef ARRAY_SIZE
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#endif
#define BIT(n) (1UL << (n))
#define BIT_ULL(n) (1ULL << (n))
#define MAKE_64BIT_MASK(shift, length) (((~0ULL) >> (64 - (length))) << (shift))
#define DIV_ROUND_UP(n, d) (((n) + (d) - 1) / (d))
#define QEMU_BUILD_BUG_ON(x) _Static_assert(!(x), #x)
#define QEMU_ALWAYS_INLINE __attribute__((always_inline))
#define QEMU_FALLTHROUGH __attribute__((fallthrough))
#define G_GNUC_UNUSED __attribute__((unused))
#ifndef likely
#define likely(x) __builtin_expect(!!(x), 1)
#define unlikely(x) __builtin_expect(!!(x), 0)
#endif
#define NANOSECONDS_PER_SECOND 1000000000LL
#define SCALE_MS 1000000LL
#define SCALE_US 1000LL

static inline uint32_t extract32(uint32_t v, int start, int len) { return (v >> start) & (~0U >> (32 - len)); }
static inline uint64_t extract64(uint64_t v, int start, int len) { return (v >> start) & (~0ULL >> (64 - len)); }
static inline int32_t sextract32(uint32_t v, int start, int len) { return ((int32_t)(v << (32 - len - start))) >> (32 - len); }
static inline int64_t sextract64(uint64_t v, int start, int len) { return ((int64_t)(v << (64 - len - start))) >> (64 - len); }
static inline uint32_t deposit32(uint32_t v, int start, int len, uint32_t f)
{ uint32_t m = (~0U >> (32 - len)) << start; return (v & ~m) | ((f << start) & m); }
static inline uint64_t deposit64(uint64_t v, int start, int len, uint64_t f)
{ uint64_t m = (~0ULL >> (64 - len)) << start; return (v & ~m) | ((f << start) & m); }
static inline int clz32(uint32_t v) { return v ? __builtin_clz(v) : 32; }
static inline int clz64(uint64_t v) { return v ? __builtin_clzll(v) : 64; }
static inline int ctz32(uint32_t v) { return v ? __builtin_ctz(v) : 32; }
static inline int ctpop32(uint32_t v) { return __builtin_popcount(v); }
static inline int ctpop16(uint16_t v) { return __builtin_popcount(v); }

/* ---- atomics (GCC builtins, seq-cst where QEMU is) */
#define qatomic_read(p) __atomic_load_n(p, __ATOMIC_RELAXED)
#define qatomic_set(p, v) __atomic_store_n(p, v, __ATOMIC_RELAXED)
#define qatomic_load_acquire(p) __atomic_load_n(p, __ATOMIC_ACQUIRE)
#define qatomic_store_release(p, v) __atomic_store_n(p, v, __ATOMIC_RELEASE)
#define qatomic_xchg(p, v) __atomic_exchange_n(p, v, __ATOMIC_SEQ_CST)
#define qatomic_or(p, v) ((void)__atomic_fetch_or(p, v, __ATOMIC_SEQ_CST))
#define qatomic_and(p, v) ((void)__atomic_fetch_and(p, v, __ATOMIC_SEQ_CST))
#define qatomic_fetch_or(p, v) __atomic_fetch_or(p, v, __ATOMIC_SEQ_CST)
#define qatomic_fetch_and(p, v) __atomic_fetch_and(p, v, __ATOMIC_SEQ_CST)
#define qatomic_fetch_inc(p) __atomic_fetch_add(p, 1, __ATOMIC_SEQ_CST)
#define qatomic_inc(p) ((void)__atomic_fetch_add(p, 1, __ATOMIC_SEQ_CST))
#define qatomic_cmpxchg(p, o, n) ({ __typeof__(*(p)) _o = (o); \
    __atomic_compare_exchange_n(p, &_o, n, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST); _o; })
#define smp_mb() __atomic_thread_fence(__ATOMIC_SEQ_CST)

/* ---- glib */
#define g_new0(T, n) ((T *)dsplle_calloc((n), sizeof(T)))
#define g_new(T, n) ((T *)dsplle_calloc((n), sizeof(T)))
#define g_malloc0(n) dsplle_calloc(1, (n))
#define g_free(p) free(p)
#define g_assert(x) do { if (!(x)) dsplle_fatal(__FILE__, __LINE__, #x); } while (0)
#define g_assert_not_reached() dsplle_fatal(__FILE__, __LINE__, "unreachable")
#define g_assert_cmpuint(a, op, b) g_assert((a) op (b))
static inline void *dsplle_calloc(size_t n, size_t s)
{ void *p = calloc(n ? n : 1, s ? s : 1); if (!p) abort(); return p; }
void dsplle_fatal(const char *file, int line, const char *what) __attribute__((noreturn));

/* ---- debug channels: no-ops */
typedef struct DebugRegs DebugRegs;
typedef struct DebugIoAccess { uint64_t pc; } DebugIoAccess;
typedef struct DebugChannel { const char *name; const void *io_format; const void *io_format_opaque; } DebugChannel;
#define debug_channel_init_child(ch, parent, nm) ((void)(parent), (ch)->name = (nm))
#define debug_channel_cleanup(ch) ((void)(ch))
#define DPRINTF(...) do { } while (0)
#define EPRINTF(...) do { } while (0)
#define dbg_enabled(...) 0

/* ---- audio sinks (implemented in dev/dsp_lle.c) */
typedef struct I2STxBus I2STxBus;      /* opaque: the port index + 1 cast to a pointer */
typedef struct I2SRxBus I2SRxBus;
typedef struct AudioLineBus AudioLineBus;
typedef struct I2SFormat { uint32_t sample_rate_hz; uint32_t channels; } I2SFormat;
typedef struct AudioLineFormat { uint32_t sample_rate_hz; uint32_t channels; } AudioLineFormat;
void i2s_tx_configure(I2STxBus *bus, const I2SFormat *format);
void i2s_tx_write(I2STxBus *bus, const int16_t *samples, size_t frames);
void i2s_rx_configure(I2SRxBus *bus, const I2SFormat *format);
void i2s_rx_read(I2SRxBus *bus, int16_t *samples, size_t frames);
void audio_line_start(AudioLineBus *bus, int port, const AudioLineFormat *format);
void audio_line_stop(AudioLineBus *bus, int port);
void audio_line_set_gain(AudioLineBus *bus, int port, int gain_mb);
void audio_line_write(AudioLineBus *bus, int port, const int16_t *frames, size_t count);

typedef struct IQBus IQBus;

/* ---- debug logging / io tracing: no-ops */
#define DEBUG_IO_ACCESS(...) do { } while (0)
#define DEBUG_LOG(ch, ...) do { if (0) printf(__VA_ARGS__); } while (0)
#define DEBUG_ERR(ch, ...) do { } while (0)
#define DEBUG_TRACE(ch, ...) do { } while (0)

/* ---- Fifo32 (only ssc.c uses it) */
typedef struct Fifo32 { uint32_t *data; uint32_t capacity, head, num; } Fifo32;
static inline void fifo32_create(Fifo32 *f, uint32_t cap) { f->data = calloc(cap, 4); f->capacity = cap; f->head = f->num = 0; }
static inline void fifo32_destroy(Fifo32 *f) { free(f->data); f->data = NULL; }
static inline void fifo32_reset(Fifo32 *f) { f->head = f->num = 0; }
static inline uint32_t fifo32_num_used(const Fifo32 *f) { return f->num; }
static inline uint32_t fifo32_num_free(Fifo32 *f) { return f->capacity - f->num; }
static inline bool fifo32_is_empty(const Fifo32 *f) { return f->num == 0; }
static inline bool fifo32_is_full(Fifo32 *f) { return f->num == f->capacity; }
static inline void fifo32_push(Fifo32 *f, uint32_t v)
{ if (f->num < f->capacity) { f->data[(f->head + f->num) % f->capacity] = v; f->num++; } }
static inline uint32_t fifo32_pop(Fifo32 *f)
{ if (!f->num) return 0; uint32_t v = f->data[f->head]; f->head = (f->head + 1) % f->capacity; f->num--; return v; }
