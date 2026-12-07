/* irq.h — interrupt lines from devices to the (virtual) VIC.
 * Devices call irq_raise(n)/irq_lower(n) (level semantics, n = VIC line 0..IRQ_LINES-1), from thread F
 * (device callbacks, timer callbacks) or thread H.  The line state is an atomic bitmap here; the VIC model
 * (T5, vic device) registers a controller callback to recompute pending/priority and request delivery.
 * Until a controller is registered, raises are only recorded (and logged once per line). */
#pragma once
#include "el71.h"

#define IRQ_LINES 160

void irq_raise(unsigned n);
void irq_lower(unsigned n);
void irq_set(unsigned n, int level);
void irq_pulse(unsigned n);          /* raise + lower (edge-ish sources) */
int  irq_level(unsigned n);

/* VIC side */
typedef void (*irq_change_fn)(unsigned n, int level);
void irq_set_controller(irq_change_fn fn);

/* Ask thread F to look at pending interrupts (from thread H: signal; from F: deliver at next safe point).
 * Weak default does nothing; T5 provides the real one. */
void irq_kick(void);
