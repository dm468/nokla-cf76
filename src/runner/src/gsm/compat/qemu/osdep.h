/* Minimal stand-in for qemu/osdep.h so the qemu GSM SIM card sources build on the phone and the host. */
#ifndef VSIM_COMPAT_OSDEP_H
#define VSIM_COMPAT_OSDEP_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <stdlib.h>
#define vsim_malloc(n) calloc(1, (n))   /* el71-native: host heap */
#define g_malloc(n) vsim_malloc(n)
#define g_new0(type, n) ((type *)vsim_malloc(sizeof(type) * (n)))
#define g_free(p) free(p)
#define g_assert(x) ((void)0)
#define g_assert_not_reached() __builtin_unreachable()
#endif
