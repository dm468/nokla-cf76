/* gbsdiag.h — firmware GBS message pool diagnostics (src/gbsdiag.c) */
#ifndef GBSDIAG_H
#define GBSDIAG_H
#include <stddef.h>
int gbs_pool_line(char *buf, size_t n);   /* "; GBS msg pool N blocks ..." for the 5 s monitor line */
unsigned gbs_pool_in_use(void);         /* blocks of the pool in use */
void gbs_pool_census(int lvl);            /* at a guest STOP: who fills the pool */
#endif
