/* gpu_replay.c — replays a tgp stream (tgp_proto.h) on OpenGL ES 1.1 with a current context.
 * Used by the phone helper (gpugl.c, Adreno) and by the PC test build (host_gpu.c, Mesa).
 * GL 1.1 -> GLES 1.1: immediate mode -> client arrays straight from the stream, QUADS -> indexed triangles,
 * QUAD_STRIP -> TRIANGLE_STRIP, POLYGON -> TRIANGLE_FAN, texgen OBJECT_LINEAR / SPHERE_MAP on the CPU,
 * GL_CLAMP -> CLAMP_TO_EDGE, display lists kept as streams, textures with generated mipmaps. */
#ifdef TGR_DESKTOP                 /* PC test build: Mesa has no GLES 1 here -> desktop GL compatibility profile */
#include <EGL/egl.h>
#define TGR_EXT
#include "tgr_desktop.h"
void tgr_load_desktop(void)
{
#define X(f) tgr_p_gl##f = (__typeof__(tgr_p_gl##f))eglGetProcAddress("gl" #f);
    TGR_FN_LIST(X)
#undef X
}
#else
#include <GLES/gl.h>
#include <GLES/glext.h>
#endif
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tgp_proto.h"
#include "gpu_replay.h"

#ifndef GL_QUADS
#define GL_QUADS 7
#define GL_QUAD_STRIP 8
#define GL_POLYGON 9
#endif
#define GL_CLAMP_ 0x2900
#define GL_TEXTURE_GEN_S_ 0x0C60
#define GL_TEXTURE_GEN_T_ 0x0C61
#define GL_S_ 0x2000
#define GL_T_ 0x2001
#define GL_SPHERE_MAP_ 0x2402
#define GL_OBJECT_LINEAR_ 0x2401
#define GL_LIGHT_MODEL_LOCAL_VIEWER_ 0x0B51
#define GL_FOG_MODE_ 0x0B65

#define MAXTEX 4096
#define MAXLIST 4096
static GLuint texname[MAXTEX];
static struct { uint32_t *w; uint32_t n; } lists[MAXLIST];
static int gen_on[2], gen_mode[2] = { GL_OBJECT_LINEAR_, GL_OBJECT_LINEAR_ };
static float gen_plane[2][4] = { { 1, 0, 0, 0 }, { 0, 1, 0, 0 } };
static int W, H;
static float *tcbuf;
static uint32_t tccap;
static uint16_t *ibuf;
static uint32_t icap;
static int depth;
static int cm_on;                 /* GL_COLOR_MATERIAL as the stream set it */
static GLuint bound = ~0u;
int tgr_verbose;

static inline float fl(uint32_t u) { union { uint32_t u; float f; } v; v.u = u; return v.f; }

void tgr_init(int w, int h)
{
    W = w; H = h;
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glPixelStorei(GL_PACK_ALIGNMENT, 4);
    glEnableClientState(GL_VERTEX_ARRAY);
    glEnableClientState(GL_NORMAL_ARRAY);
    glEnableClientState(GL_COLOR_ARRAY);
    glEnableClientState(GL_TEXTURE_COORD_ARRAY);
    glViewport(0, 0, w, h);
    /* desktop GL defaults the game may rely on (GLES has the same ones; listed for clarity) */
    glDisable(GL_DITHER);
}

void tgr_reset(void)
{
    for (int i = 0; i < MAXTEX; i++)
        if (texname[i]) { glDeleteTextures(1, &texname[i]); texname[i] = 0; }
    for (int i = 0; i < MAXLIST; i++) { free(lists[i].w); lists[i].w = NULL; lists[i].n = 0; }
    gen_on[0] = gen_on[1] = 0;
    glBindTexture(GL_TEXTURE_2D, 0);
    bound = 0;
}

static uint16_t *idx_room(uint32_t n)
{
    if (n > icap) {
        icap = n + 4096;
        ibuf = realloc(ibuf, icap * 2);
    }
    return ibuf;
}

/* texgen on the CPU: s,t into tcbuf (2 floats per vertex) */
static const float *texgen(const tgp_vtx_t *v, uint32_t n)
{
    if (n > tccap) { tccap = n + 4096; tcbuf = realloc(tcbuf, tccap * 8); }
    float mv[16];
    int sphere = (gen_on[0] && gen_mode[0] == GL_SPHERE_MAP_) || (gen_on[1] && gen_mode[1] == GL_SPHERE_MAP_);
    if (sphere) glGetFloatv(GL_MODELVIEW_MATRIX, mv);
    for (uint32_t i = 0; i < n; i++) {
        float st[2] = { v[i].s, v[i].t };
        float sm[2] = { 0, 0 };
        if (sphere) {
            /* eye position u (normalised) and eye normal n (modelview without translation; the game's matrices
               are rigid, so the inverse transpose is the matrix itself) */
            float x = v[i].x, y = v[i].y, z = v[i].z;
            float ex = mv[0] * x + mv[4] * y + mv[8] * z + mv[12];
            float ey = mv[1] * x + mv[5] * y + mv[9] * z + mv[13];
            float ez = mv[2] * x + mv[6] * y + mv[10] * z + mv[14];
            float l = sqrtf(ex * ex + ey * ey + ez * ez);
            if (l > 0) { ex /= l; ey /= l; ez /= l; }
            float nx = mv[0] * v[i].nx + mv[4] * v[i].ny + mv[8] * v[i].nz;
            float ny = mv[1] * v[i].nx + mv[5] * v[i].ny + mv[9] * v[i].nz;
            float nz = mv[2] * v[i].nx + mv[6] * v[i].ny + mv[10] * v[i].nz;
            float nl = sqrtf(nx * nx + ny * ny + nz * nz);
            if (nl > 0) { nx /= nl; ny /= nl; nz /= nl; }
            float d = 2 * (nx * ex + ny * ey + nz * ez);
            float rx = ex - d * nx, ry = ey - d * ny, rz = ez - d * nz + 1;
            float m = 2 * sqrtf(rx * rx + ry * ry + rz * rz);
            if (m > 0) { sm[0] = rx / m + 0.5f; sm[1] = ry / m + 0.5f; }
        }
        for (int c = 0; c < 2; c++) {
            if (!gen_on[c]) continue;
            if (gen_mode[c] == GL_SPHERE_MAP_) st[c] = sm[c];
            else st[c] = gen_plane[c][0] * v[i].x + gen_plane[c][1] * v[i].y + gen_plane[c][2] * v[i].z + gen_plane[c][3];
        }
        tcbuf[2 * i] = st[0];
        tcbuf[2 * i + 1] = st[1];
    }
    return tcbuf;
}

static void set_arrays(const tgp_vtx_t *v, uint32_t n)
{
    glVertexPointer(3, GL_FLOAT, sizeof(tgp_vtx_t), &v->x);
    glNormalPointer(GL_FLOAT, sizeof(tgp_vtx_t), &v->nx);
    glColorPointer(4, GL_UNSIGNED_BYTE, sizeof(tgp_vtx_t), &v->rgba);
    if (gen_on[0] || gen_on[1]) glTexCoordPointer(2, GL_FLOAT, 0, texgen(v, n));
    else glTexCoordPointer(2, GL_FLOAT, sizeof(tgp_vtx_t), &v->s);
}

static void draw_prim(uint32_t mode, const tgp_vtx_t *v, uint32_t n)
{
    if (!n) return;
    set_arrays(v, n);
    switch (mode) {
    case GL_QUADS: {
        uint32_t q = n / 4;
        uint16_t *ix = idx_room(q * 6);
        for (uint32_t k = 0; k < q; k++) {
            uint16_t b = (uint16_t)(k * 4);
            ix[6 * k] = b; ix[6 * k + 1] = b + 1; ix[6 * k + 2] = b + 2;
            ix[6 * k + 3] = b; ix[6 * k + 4] = b + 2; ix[6 * k + 5] = b + 3;
        }
        if (n <= 65536) glDrawElements(GL_TRIANGLES, q * 6, GL_UNSIGNED_SHORT, ix);
        break;
    }
    case GL_QUAD_STRIP: glDrawArrays(GL_TRIANGLE_STRIP, 0, n & ~1u); break;
    case GL_POLYGON: glDrawArrays(GL_TRIANGLE_FAN, 0, n); break;
    default: glDrawArrays(mode, 0, n); break;
    }
}

static void teximage(const uint32_t *p)
{
    int w = p[0], h = p[1], fmt = p[2];
    const unsigned char *px = (const unsigned char *)(p + 3);
    int bpp = fmt == GL_RGBA ? 4 : fmt == GL_RGB ? 3 : fmt == GL_LUMINANCE_ALPHA ? 2 : 1;
    int pw = 1, ph = 1;
    while (pw < w && pw < 1024) pw <<= 1;
    while (ph < h && ph < 1024) ph <<= 1;
    unsigned char *tmp = NULL;
    if (pw != w || ph != h) {        /* GLES 1.1: powers of two only -> nearest-pixel resize */
        tmp = malloc((size_t)pw * ph * bpp);
        if (!tmp) return;
        for (int y = 0; y < ph; y++)
            for (int x = 0; x < pw; x++)
                memcpy(tmp + ((size_t)y * pw + x) * bpp, px + ((size_t)(y * h / ph) * w + x * w / pw) * bpp, bpp);
        px = tmp;
    }
    glTexParameteri(GL_TEXTURE_2D, GL_GENERATE_MIPMAP, GL_TRUE);
    glTexImage2D(GL_TEXTURE_2D, 0, fmt, pw, ph, 0, fmt, GL_UNSIGNED_BYTE, px);
    free(tmp);
}

static void fixface_mat(uint32_t face, uint32_t pname, const float *v)
{
    (void)face;                       /* GLES 1.1 takes GL_FRONT_AND_BACK only */
    glMaterialfv(GL_FRONT_AND_BACK, pname, v);
}

int tgr_run(const uint32_t *w, uint32_t n)
{
    const uint32_t *end = w + n;
    if (++depth > 8) { depth--; return -1; }
    while (w < end) {
        uint32_t h = *w++, op = TGP_OP(h), len = TGP_LEN(h);
        const uint32_t *p = w;
        if (w + len > end) { fprintf(stderr, "tgr: truncated op %u len %u\n", op, len); depth--; return -1; }
        w += len;
        switch (op) {
        case TGP_NOP: break;
        case TGP_ENABLE: case TGP_DISABLE: {
            uint32_t c = p[0];
            int on = op == TGP_ENABLE;
            if (c == GL_COLOR_MATERIAL) cm_on = on;
            if (c == GL_TEXTURE_GEN_S_) gen_on[0] = on;
            else if (c == GL_TEXTURE_GEN_T_) gen_on[1] = on;
            else if (on) glEnable(c);
            else glDisable(c);
            break;
        }
        case TGP_SHADEMODEL: glShadeModel(p[0]); break;
        case TGP_DEPTHMASK: glDepthMask(p[0] ? GL_TRUE : GL_FALSE); break;
        case TGP_DEPTHFUNC: glDepthFunc(p[0]); break;
        case TGP_CULLFACE: glCullFace(p[0]); break;
        case TGP_FRONTFACE: glFrontFace(p[0]); break;
        case TGP_BLENDFUNC: glBlendFunc(p[0], p[1]); break;
        case TGP_ALPHAFUNC: glAlphaFunc(p[0], fl(p[1])); break;
        case TGP_MATRIXMODE: glMatrixMode(p[0]); break;
        case TGP_LOADIDENTITY: glLoadIdentity(); break;
        case TGP_PUSHMATRIX: glPushMatrix(); break;
        case TGP_POPMATRIX: glPopMatrix(); break;
        case TGP_TRANSLATE: glTranslatef(fl(p[0]), fl(p[1]), fl(p[2])); break;
        case TGP_ROTATE: glRotatef(fl(p[0]), fl(p[1]), fl(p[2]), fl(p[3])); break;
        case TGP_SCALE: glScalef(fl(p[0]), fl(p[1]), fl(p[2])); break;
        case TGP_MULTMATRIX: glMultMatrixf((const float *)p); break;
        case TGP_LOADMATRIX: glLoadMatrixf((const float *)p); break;
        case TGP_ORTHO: glOrthof(fl(p[0]), fl(p[1]), fl(p[2]), fl(p[3]), fl(p[4]), fl(p[5])); break;
        case TGP_FRUSTUM: glFrustumf(fl(p[0]), fl(p[1]), fl(p[2]), fl(p[3]), fl(p[4]), fl(p[5])); break;
        case TGP_VIEWPORT: glViewport(p[0], p[1], p[2], p[3]); break;
        case TGP_CLEARCOLOR: glClearColor(fl(p[0]), fl(p[1]), fl(p[2]), fl(p[3])); break;
        case TGP_CLEAR: glClear(p[0] & (GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT)); break;
        case TGP_LIGHTF: glLightf(p[0], p[1], fl(p[2])); break;
        case TGP_LIGHTFV: glLightfv(p[0], p[1], (const float *)(p + 2)); break;
        case TGP_LIGHTMODELFV: glLightModelfv(p[0], (const float *)(p + 1)); break;
        case TGP_LIGHTMODELI: if (p[0] != GL_LIGHT_MODEL_LOCAL_VIEWER_) glLightModelf(p[0], (float)p[1]); break;
        case TGP_MATERIALF: glMaterialf(GL_FRONT_AND_BACK, p[1], fl(p[2])); break;
        case TGP_MATERIALFV: fixface_mat(p[0], p[1], (const float *)(p + 2)); break;
        case TGP_FOGF: glFogf(p[0], fl(p[1])); break;
        case TGP_FOGFV: glFogfv(p[0], (const float *)(p + 1)); break;
        case TGP_FOGI: glFogf(p[0], (float)p[1]); break;
        case TGP_TEXENV: glTexEnvi(GL_TEXTURE_ENV, p[0], p[1]); break;
        case TGP_TEXPARAM: glTexParameteri(GL_TEXTURE_2D, p[0], p[1] == GL_CLAMP_ ? GL_CLAMP_TO_EDGE : p[1]); break;
        case TGP_TEXGENMODE: if (p[0] - GL_S_ < 2) gen_mode[p[0] - GL_S_] = p[1]; break;
        case TGP_TEXGENPLANE: if (p[0] - GL_S_ < 2) memcpy(gen_plane[p[0] - GL_S_], p + 1, 16); break;
        case TGP_BINDTEX: {
            uint32_t id = p[0];
            if (id >= MAXTEX) break;
            if (id && !texname[id]) glGenTextures(1, &texname[id]);
            if (bound != (id ? texname[id] : 0)) { bound = id ? texname[id] : 0; glBindTexture(GL_TEXTURE_2D, bound); }
            break;
        }
        case TGP_TEXIMAGE: teximage(p); break;
        case TGP_DELTEX:
            if (p[0] < MAXTEX && texname[p[0]]) { if (bound == texname[p[0]]) bound = ~0u; glDeleteTextures(1, &texname[p[0]]); texname[p[0]] = 0; }
            break;
        case TGP_PRIM:
            if ((p[0] & TGP_PRIM_CM) && !cm_on) {
                glEnable(GL_COLOR_MATERIAL);
                draw_prim(p[0] & 0xFFFF, (const tgp_vtx_t *)(p + 2), p[1]);
                glDisable(GL_COLOR_MATERIAL);
            } else draw_prim(p[0] & 0xFFFF, (const tgp_vtx_t *)(p + 2), p[1]);
            break;
        case TGP_PRIMIDX: {
            uint32_t mode = p[0], nv = p[1], ni = p[2];
            const tgp_vtx_t *v = (const tgp_vtx_t *)(p + 3);
            set_arrays(v, nv);
            glDrawElements(mode, ni, GL_UNSIGNED_SHORT, p + 3 + nv * TGP_VTX_WORDS);
            break;
        }
        case TGP_LISTDEF:
            if (p[0] < MAXLIST && len >= 1) {
                free(lists[p[0]].w);
                lists[p[0]].w = malloc((len - 1) * 4 + 4);
                if (lists[p[0]].w) memcpy(lists[p[0]].w, p + 1, (len - 1) * 4);
                lists[p[0]].n = lists[p[0]].w ? len - 1 : 0;
            }
            break;
        case TGP_CALLLIST:
            if (p[0] < MAXLIST && lists[p[0]].w) tgr_run(lists[p[0]].w, lists[p[0]].n);
            break;
        case TGP_STENCILFUNC: glStencilFunc(p[0], p[1], p[2]); break;
        case TGP_STENCILOP: glStencilOp(p[0], p[1], p[2]); break;
        case TGP_CLEARSTENCIL: glClearStencil(p[0]); break;
        case TGP_COLORMASK: glColorMask(p[0], p[1], p[2], p[3]); break;
        case TGP_POLYOFFSET: glPolygonOffset(fl(p[0]), fl(p[1])); break;
        case TGP_RESET: tgr_reset(); break;
        default:
            if (tgr_verbose) fprintf(stderr, "tgr: unknown op %u\n", op);
            break;
        }
    }
    depth--;
    return 0;
}

/* the picture: RGBA read-back -> 0x00RRGGBB, row 0 = top */
static uint32_t *rbuf;
void tgr_read(uint32_t *out)
{
    static int rgb = -1;
    if (rgb < 0) {           /* the implementation's own read format (Adreno 308: GL_RGB / UNSIGNED_BYTE) is cheaper */
        GLint f = 0, t = 0;
#ifndef TGR_DESKTOP
        glGetIntegerv(GL_IMPLEMENTATION_COLOR_READ_FORMAT_OES, &f);
        glGetIntegerv(GL_IMPLEMENTATION_COLOR_READ_TYPE_OES, &t);
#endif
        /* measured on the Adreno 308 (2026-12-10): RGB 65 ms per 320x240 frame (driver CPU path), RGBA 10.5 ms */
        rgb = f == GL_RGB && t == GL_UNSIGNED_BYTE && getenv("TGR_READ_RGB") != NULL;
        fprintf(stderr, "tgr: read-back as %s\n", rgb ? "RGB" : "RGBA");
    }
    if (!rbuf) rbuf = malloc((size_t)W * H * 4);
    if (rgb) {
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadPixels(0, 0, W, H, GL_RGB, GL_UNSIGNED_BYTE, rbuf);
        const unsigned char *b = (const unsigned char *)rbuf;
        for (int y = 0; y < H; y++) {
            const unsigned char *s = b + (size_t)(H - 1 - y) * W * 3;
            uint32_t *d = out + (size_t)y * W;
            for (int x = 0; x < W; x++, s += 3) d[x] = (uint32_t)s[0] << 16 | s[1] << 8 | s[2];
        }
        return;
    }
    glReadPixels(0, 0, W, H, GL_RGBA, GL_UNSIGNED_BYTE, rbuf);
    for (int y = 0; y < H; y++) {
        const uint32_t *s = rbuf + (size_t)(H - 1 - y) * W;
        uint32_t *d = out + (size_t)y * W;
        for (int x = 0; x < W; x++) {
            uint32_t c = s[x];   /* bytes r g b a */
            d[x] = (c & 0xFF) << 16 | (c & 0xFF00) | (c >> 16 & 0xFF);
        }
    }
}
