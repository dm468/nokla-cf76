/* gltest — feasibility probe: EGL pbuffer + GLES 1.1 on the Nokia 2780 Adreno, draw + glReadPixels at WxH.
 * Build: port/gpu/build.sh.  Run as root on the phone: gltest [frames] [tris] */
#include <EGL/egl.h>
#include <GLES/gl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
#define W 320
#define H 240

int main(int argc, char **argv)
{
    int frames = argc > 1 ? atoi(argv[1]) : 100, tris = argc > 2 ? atoi(argv[2]) : 3000;
    setvbuf(stdout, NULL, _IONBF, 0);
    double t0 = now();
    printf("start\n");
    EGLDisplay d = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    printf("display %p\n", d);
    EGLint ma, mi;
    if (!eglInitialize(d, &ma, &mi)) { printf("eglInitialize failed 0x%x\n", eglGetError()); return 1; }
    printf("EGL %d.%d vendor=%s version=%s\n", ma, mi, eglQueryString(d, EGL_VENDOR), eglQueryString(d, EGL_VERSION));
    printf("EGL ext: %s\n", eglQueryString(d, EGL_EXTENSIONS));
    EGLint ca[] = { EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_ES_BIT,
                    EGL_RED_SIZE, 5, EGL_GREEN_SIZE, 6, EGL_BLUE_SIZE, 5, EGL_DEPTH_SIZE, 16, EGL_NONE };
    EGLConfig cfg; EGLint n = 0;
    if (!eglChooseConfig(d, ca, &cfg, 1, &n) || n < 1) { printf("no config 0x%x\n", eglGetError()); return 1; }
    EGLint r, g, b, a, z;
    eglGetConfigAttrib(d, cfg, EGL_RED_SIZE, &r); eglGetConfigAttrib(d, cfg, EGL_GREEN_SIZE, &g);
    eglGetConfigAttrib(d, cfg, EGL_BLUE_SIZE, &b); eglGetConfigAttrib(d, cfg, EGL_ALPHA_SIZE, &a);
    eglGetConfigAttrib(d, cfg, EGL_DEPTH_SIZE, &z);
    printf("config r%d g%d b%d a%d z%d\n", r, g, b, a, z);
    EGLint sa[] = { EGL_WIDTH, W, EGL_HEIGHT, H, EGL_NONE };
    EGLSurface s = eglCreatePbufferSurface(d, cfg, sa);
    if (s == EGL_NO_SURFACE) { printf("pbuffer failed 0x%x\n", eglGetError()); return 1; }
    EGLint xa[] = { EGL_CONTEXT_CLIENT_VERSION, 1, EGL_NONE };
    EGLContext c = eglCreateContext(d, cfg, EGL_NO_CONTEXT, xa);
    if (c == EGL_NO_CONTEXT) { printf("context failed 0x%x\n", eglGetError()); return 1; }
    if (!eglMakeCurrent(d, s, s, c)) { printf("makecurrent failed 0x%x\n", eglGetError()); return 1; }
    if (getenv("GLT_WAIT")) {     /* context made while the composer runs; continue when the file exists */
        printf("waiting for %s\n", getenv("GLT_WAIT"));
        while (access(getenv("GLT_WAIT"), 0)) usleep(100000);
        printf("go\n");
    }
    printf("GL %s | %s | %s  init %.1f ms\n", glGetString(GL_VENDOR), glGetString(GL_RENDERER), glGetString(GL_VERSION),
           (now() - t0) * 1e3);
    GLint fmt = 0, typ = 0;
    glGetIntegerv(0x8B9B /* IMPLEMENTATION_COLOR_READ_FORMAT_OES */, &fmt);
    glGetIntegerv(0x8B9A /* IMPLEMENTATION_COLOR_READ_TYPE_OES */, &typ);
    printf("read fmt 0x%x type 0x%x\n", fmt, typ);

    /* a 256x256 texture */
    unsigned short *tex = malloc(256 * 256 * 2);
    for (int i = 0; i < 256 * 256; i++) tex[i] = ((i >> 4) ^ (i >> 12)) & 1 ? 0xF800 : 0x07E0;
    GLuint tid; glGenTextures(1, &tid); glBindTexture(GL_TEXTURE_2D, tid);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, 256, 256, 0, GL_RGB, GL_UNSIGNED_SHORT_5_6_5, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glEnable(GL_TEXTURE_2D); glEnable(GL_DEPTH_TEST); glEnable(GL_FOG); glFogf(GL_FOG_MODE, GL_LINEAR);
    glFogf(GL_FOG_START, 1); glFogf(GL_FOG_END, 10);
    glViewport(0, 0, W, H);
    glMatrixMode(GL_PROJECTION); glLoadIdentity(); glFrustumf(-1, 1, -0.75f, 0.75f, 1, 20);
    glMatrixMode(GL_MODELVIEW);
    float *v = malloc(tris * 9 * sizeof(float)), *t = malloc(tris * 6 * sizeof(float));
    srand(1);
    for (int i = 0; i < tris * 9; i++) v[i] = (rand() % 2000) / 1000.0f - 1;
    for (int i = 0; i < tris * 6; i++) t[i] = (rand() % 1000) / 1000.0f;
    glEnableClientState(GL_VERTEX_ARRAY); glEnableClientState(GL_TEXTURE_COORD_ARRAY);
    glVertexPointer(3, GL_FLOAT, 0, v); glTexCoordPointer(2, GL_FLOAT, 0, t);
    unsigned short *px = malloc(W * H * 2);
    unsigned char *px4 = malloc(W * H * 4);
    double tdraw = 0, tread = 0, tread4 = 0;
    for (int f = 0; f < frames; f++) {
        double a0 = now();
        glClearColor(0.3f, 0.5f, 0.8f, 1); glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glLoadIdentity(); glTranslatef(0, 0, -4); glRotatef(f * 3.0f, 0, 1, 0.3f);
        glDrawArrays(GL_TRIANGLES, 0, tris * 3);
        double a1 = now();
        glReadPixels(0, 0, W, H, GL_RGB, GL_UNSIGNED_SHORT_5_6_5, px);
        double a2 = now();
        if (f % 10 == 0) { glReadPixels(0, 0, W, H, GL_RGBA, GL_UNSIGNED_BYTE, px4); tread4 += now() - a2; }
        tdraw += a1 - a0; tread += a2 - a1;
    }
    printf("frames %d tris %d: submit %.2f ms, submit+finish+read565 %.2f ms, read8888 %.2f ms/frame -> %.1f fps; err 0x%x\n",
           frames, tris, tdraw * 1e3 / frames, tread * 1e3 / frames, tread4 * 1e3 / ((frames + 9) / 10),
           frames / (tdraw + tread), glGetError());
    /* a frame-only read (no draw): pure readback cost */
    double b0 = now();
    for (int i = 0; i < 20; i++) glReadPixels(0, 0, W, H, GL_RGB, GL_UNSIGNED_SHORT_5_6_5, px);
    printf("idle read565 %.2f ms\n", (now() - b0) * 1e3 / 20);
    printf("pixel[0]=%04x pixel[mid]=%04x\n", px[0], px[W * H / 2 + W / 2]);
    FILE *fo = fopen("/data/local/tmp/gpuel/gltest.raw", "wb");
    if (fo) { fwrite(px, 2, W * H, fo); fclose(fo); }
    eglMakeCurrent(d, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    eglDestroyContext(d, c); eglDestroySurface(d, s); eglTerminate(d);
    printf("ok\n");
    return 0;
}
