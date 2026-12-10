/* gpu_egl.c — EGL pbuffer + GLES 1.1 context of w x h (phone: Adreno via the default display; PC: Mesa surfaceless),
 * and a GLES 2 context on the same pbuffer (tgp2_proto.h jobs; both are made at the start: on the Nokia a context
 * made after the composer stopped hangs).  tge_use(1 | 2) makes one current.  TGE_GLES2_ONLY: no GLES 1.1 context
 * (OpenLara's PC test: Mesa has no GLES 1 here). */
#include <EGL/egl.h>
#include <EGL/eglext.h>
#ifdef TGR_DESKTOP
#define TGR_EXT extern
#include "tgr_desktop.h"
#define TGE_API EGL_OPENGL_API
#define TGE_BIT EGL_OPENGL_BIT
#else
#ifdef TGE_GLES2_ONLY
#include <GLES2/gl2.h>
#else
#include <GLES/gl.h>
#endif
#define TGE_API EGL_OPENGL_ES_API
#ifdef TGE_GLES2_ONLY
#define TGE_BIT EGL_OPENGL_ES2_BIT
#else
#define TGE_BIT (EGL_OPENGL_ES_BIT | EGL_OPENGL_ES2_BIT)
#endif
#endif
#include <stdio.h>
#include <string.h>
#include "gpu_egl.h"

static EGLDisplay dpy = EGL_NO_DISPLAY;
static EGLSurface surf = EGL_NO_SURFACE;
static EGLContext ctx = EGL_NO_CONTEXT, ctx2 = EGL_NO_CONTEXT;
static int cur_mode;


int tge_init(int w, int h, char *info, int infolen)
{
#ifdef TGE_SURFACELESS
    PFNEGLGETPLATFORMDISPLAYEXTPROC gpd = (PFNEGLGETPLATFORMDISPLAYEXTPROC)eglGetProcAddress("eglGetPlatformDisplayEXT");
    dpy = gpd ? gpd(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, NULL) : EGL_NO_DISPLAY;
    if (dpy == EGL_NO_DISPLAY)
#endif
        dpy = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    EGLint ma, mi;
    if (dpy == EGL_NO_DISPLAY || !eglInitialize(dpy, &ma, &mi)) {
        snprintf(info, infolen, "eglInitialize failed 0x%x", eglGetError());
        return 0;
    }
    /* stencil wanted (the game's shadows), then without */
    /* alpha (OpenLara copies the frame into an RGBA texture for the water refraction: glCopyTexSubImage2D from an RGB
     * pbuffer into RGBA is GL_INVALID_OPERATION on the Adreno), 24-bit depth (OpenLara) and stencil (Tux Racer) wanted; the last one without GLES 2 (old drivers) */
    static const EGLint want[4][17] = {
        { EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, TGE_BIT, EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8,
          EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, 8, EGL_DEPTH_SIZE, 24, EGL_STENCIL_SIZE, 8, EGL_NONE },
        { EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, TGE_BIT, EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8,
          EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, 8, EGL_DEPTH_SIZE, 16, EGL_STENCIL_SIZE, 8, EGL_NONE },
        { EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, TGE_BIT, EGL_RED_SIZE, 5, EGL_GREEN_SIZE, 6,
          EGL_BLUE_SIZE, 5, EGL_DEPTH_SIZE, 16, EGL_NONE },
        { EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_ES_BIT, EGL_RED_SIZE, 5, EGL_GREEN_SIZE, 6,
          EGL_BLUE_SIZE, 5, EGL_DEPTH_SIZE, 16, EGL_NONE },
    };
    EGLConfig cfg;
    EGLint n = 0;
#ifdef TGR_DESKTOP
    int ncfg = 3;
#else
    int ncfg = 4;
#endif
    for (int i = 0; i < ncfg && n < 1; i++)
        if (!eglChooseConfig(dpy, want[i], &cfg, 1, &n)) n = 0;
    if (n < 1) { snprintf(info, infolen, "no EGL config 0x%x", eglGetError()); return 0; }
    EGLint sa[] = { EGL_WIDTH, w, EGL_HEIGHT, h, EGL_NONE };
    surf = eglCreatePbufferSurface(dpy, cfg, sa);
    if (surf == EGL_NO_SURFACE) { snprintf(info, infolen, "pbuffer failed 0x%x", eglGetError()); return 0; }
    eglBindAPI(TGE_API);
#ifdef TGR_DESKTOP
    EGLint ca[] = { EGL_NONE };
#else
    EGLint ca[] = { EGL_CONTEXT_CLIENT_VERSION, 1, EGL_NONE };
#endif
#ifndef TGR_DESKTOP
    {   /* GLES 2 context (tgp2 jobs), same config and pbuffer */
        EGLint rt = 0;
        eglGetConfigAttrib(dpy, cfg, EGL_RENDERABLE_TYPE, &rt);
        EGLint ca2[] = { EGL_CONTEXT_CLIENT_VERSION, 2, EGL_NONE };
        if (rt & EGL_OPENGL_ES2_BIT) ctx2 = eglCreateContext(dpy, cfg, EGL_NO_CONTEXT, ca2);
        if (ctx2 == EGL_NO_CONTEXT) fprintf(stderr, "gpu_egl: no GLES 2 context (0x%x)\n", eglGetError());
    }
#endif
#ifndef TGE_GLES2_ONLY
    ctx = eglCreateContext(dpy, cfg, EGL_NO_CONTEXT, ca);
    if (ctx == EGL_NO_CONTEXT) { snprintf(info, infolen, "context failed 0x%x", eglGetError()); return 0; }
    if (!eglMakeCurrent(dpy, surf, surf, ctx)) { snprintf(info, infolen, "makecurrent failed 0x%x", eglGetError()); return 0; }
    cur_mode = 1;
#else
    (void)ca;
    if (ctx2 == EGL_NO_CONTEXT || !eglMakeCurrent(dpy, surf, surf, ctx2)) { snprintf(info, infolen, "GLES 2 context failed 0x%x", eglGetError()); return 0; }
    cur_mode = 2;
#endif
#ifdef TGR_DESKTOP
    tgr_load_desktop();
#endif
    EGLint st = 0;
    eglGetConfigAttrib(dpy, cfg, EGL_STENCIL_SIZE, &st);
    snprintf(info, infolen, "%s s%d", (const char *)glGetString(GL_RENDERER), st);
    return 1;
}

void tge_fini(void)
{
    if (dpy == EGL_NO_DISPLAY) return;
    eglMakeCurrent(dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    if (ctx != EGL_NO_CONTEXT) eglDestroyContext(dpy, ctx);
    if (ctx2 != EGL_NO_CONTEXT) eglDestroyContext(dpy, ctx2);
    if (surf != EGL_NO_SURFACE) eglDestroySurface(dpy, surf);
    eglTerminate(dpy);
    dpy = EGL_NO_DISPLAY; ctx = ctx2 = EGL_NO_CONTEXT; surf = EGL_NO_SURFACE;
    cur_mode = 0;
}

int tge_has2(void) { return ctx2 != EGL_NO_CONTEXT; }

/* make the GLES 1.1 (1) or GLES 2 (2) context current; 0 = not there */
int tge_use(int mode)
{
    if (mode == cur_mode) return 1;
    EGLContext c = mode == 2 ? ctx2 : ctx;
    if (dpy == EGL_NO_DISPLAY || c == EGL_NO_CONTEXT || !eglMakeCurrent(dpy, surf, surf, c)) return 0;
    cur_mode = mode;
    return 1;
}
