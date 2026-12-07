/* irq.c — interrupt line levels (irq.h).  The VIC model (T5) plugs in via irq_set_controller(). */
#include "irq.h"
#include "log.h"

static volatile uint32_t level[(IRQ_LINES + 31) / 32];
static irq_change_fn controller;

void irq_set_controller(irq_change_fn fn) { controller = fn; }

void irq_set(unsigned n, int lv)
{
    if (n >= IRQ_LINES) { LOGE("irq", "bad irq line %u", n); return; }
    uint32_t bit = 1u << (n & 31), old;
    if (lv) old = __atomic_fetch_or(&level[n >> 5], bit, __ATOMIC_SEQ_CST);
    else old = __atomic_fetch_and(&level[n >> 5], ~bit, __ATOMIC_SEQ_CST);
    if (!!(old & bit) == !!lv) return;
    if (controller) controller(n, lv);
    else if (lv && log_once(0x1000000000ull | n)) LOGD("irq", "line %u raised, no controller yet", n);
}

void irq_raise(unsigned n) { irq_set(n, 1); }
void irq_lower(unsigned n) { irq_set(n, 0); }
void irq_pulse(unsigned n) { irq_set(n, 1); irq_set(n, 0); }
int irq_level(unsigned n) { return n < IRQ_LINES && (level[n >> 5] >> (n & 31) & 1); }

__attribute__((weak)) void irq_kick(void) {}
