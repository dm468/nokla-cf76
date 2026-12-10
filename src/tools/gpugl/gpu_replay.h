/* gpu_replay.h — tgp stream -> GLES 1.1 (gpu_replay.c); needs a current context of w x h */
#ifndef GPU_REPLAY_H
#define GPU_REPLAY_H
#include <stdint.h>
void tgr_init(int w, int h);
void tgr_reset(void);
int tgr_run(const uint32_t *words, uint32_t n);
void tgr_read(uint32_t *out);          /* w*h 0x00RRGGBB, row 0 = top */
extern int tgr_verbose;
#endif
