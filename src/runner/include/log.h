/* log.h — logging for the runner.
 * One sink: stderr (default) or the --log file.  Safe to call from trap handlers (they interrupt guest code,
 * never libc).  Category strings are short tags: "mmio", "trap", "hle", "mem", "lcd"...
 * log_once(key) is the bring-up tool: true only the first time a key is seen (e.g. (pc<<32)|addr). */
#pragma once
#include <stdarg.h>
#include "el71.h"

enum { LOG_ERR = 0, LOG_WARN, LOG_INFO, LOG_DBG, LOG_TRACE };
extern int log_level;   /* messages with lvl > log_level are dropped; default LOG_INFO, -v raises */

void log_init(const char *path);              /* NULL = stderr */
void log_msg(int lvl, const char *cat, const char *fmt, ...) PRINTF(3, 4);
void log_vmsg(int lvl, const char *cat, const char *fmt, va_list ap);
void log_flush(void);
bool log_once(uint64_t key);                  /* global set; true on first sight */

#define LOGE(cat, ...) log_msg(LOG_ERR, cat, __VA_ARGS__)
#define LOGW(cat, ...) log_msg(LOG_WARN, cat, __VA_ARGS__)
#define LOGI(cat, ...) log_msg(LOG_INFO, cat, __VA_ARGS__)
#define LOGD(cat, ...) do { if (log_level >= LOG_DBG) log_msg(LOG_DBG, cat, __VA_ARGS__); } while (0)
#define LOGT(cat, ...) do { if (log_level >= LOG_TRACE) log_msg(LOG_TRACE, cat, __VA_ARGS__); } while (0)

/* Fatal stop: logs, runs exit hooks (counter dump, png...), exits with code 2. */
void die(const char *fmt, ...) PRINTF(1, 2) NORETURN;
extern void (*die_hook)(const char *msg);   /* crash.c (crash screen); may not return */

/* Exit hooks run by die() and normal exit (LIFO).  Used for "top-50 trap PCs", last frame PNG, etc. */
void at_exit_hook(void (*fn)(void));
void run_exit_hooks(void);
NORETURN void runner_exit(int code);           /* run hooks + _exit(code) */

/* hex dump of guest regs + 64 stack words + current Nucleus task name (if SDRAM readable) */
struct cpu_regs;
void log_guest_state(int lvl, const char *cat, const struct cpu_regs *r);
