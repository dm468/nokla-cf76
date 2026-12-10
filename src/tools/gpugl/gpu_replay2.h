/* gpu_replay2.h — GLES 2 jobs (tgp2_proto.h) -> OpenGL ES 2.0 (gpu_replay2.c); needs a current GLES 2 context */
#ifndef GPU_REPLAY2_H
#define GPU_REPLAY2_H
#include <stdint.h>
void t2_init(int w, int h);
void t2_reset(void);
/* returns 1 when a T2_READPIXELS wrote pix_out, 0 otherwise, -1 = broken stream */
int t2_run(const uint32_t *words, uint32_t n, uint32_t *pix_out);
void t2_read(uint32_t *out);          /* w*h 0x00RRGGBB, row 0 = top */
extern int t2_verbose;
#endif
