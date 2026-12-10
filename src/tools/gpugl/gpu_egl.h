#ifndef GPU_EGL_H
#define GPU_EGL_H
int tge_init(int w, int h, char *info, int infolen);   /* 1 = context current */
void tge_fini(void);
int tge_has2(void);                                     /* a GLES 2 context exists */
int tge_use(int mode);                                  /* 1 = GLES 1.1, 2 = GLES 2 current */
#endif
