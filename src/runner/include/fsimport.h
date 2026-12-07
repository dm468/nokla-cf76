/* fsimport.h — --import HOSTDIR=0:\DIR[,exit]: copy a host tree into the EL71 FS through the firmware's own
 * file API (see src/fsimport.c). */
#pragma once
#include "el71.h"

void fsimport_add(const char *spec);   /* --import SPEC, repeatable (main.c) */
/* called by hostnet.c at the end of hostnet_ctl (netfw BTPAN task): true = the import took over the guest */
bool fsimport_hook(cpu_regs_t *r);
