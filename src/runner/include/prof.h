/* prof.h — --prof[=HZ] statistical CPU profiler (src/prof.c, M2-T2) */
#pragma once
void prof_start(unsigned hz, unsigned start_s);   /* samples before start_s seconds are discarded */
