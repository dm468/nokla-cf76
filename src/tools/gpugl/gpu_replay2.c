/* gpu_replay2.c — replays a GLES 2 job (tgp2_proto.h) one-to-one on OpenGL ES 2.0 with a current context.
 * Used by the phone helper (gpugl.c, Adreno 308) and by OpenLara's PC test build (Mesa, surfaceless EGL).
 * The ELF names its objects; here they map to GL names.  Uniform locations: ELF name id -> GL location per program. */
#include <GLES2/gl2.h>
#include <GLES2/gl2ext.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tgp_proto.h"
#include "tgp2_proto.h"
#include "gpu_replay2.h"

static GLuint obj[T2K_N][T2_MAXOBJ];
static GLint *uloc[T2_MAXOBJ];          /* per ELF program: T2_MAXUNI locations (-1 = none), lazily allocated */
static uint32_t cur_prog;
static int W, H;
static uint32_t *rbuf;
static unsigned nerr;
int t2_verbose;

static inline float fl(uint32_t u) { union { uint32_t u; float f; } v; v.u = u; return v.f; }

static void errlog(const char *what, uint32_t op)
{
    if (nerr++ < 40) fprintf(stderr, "t2: %s (op 0x%02x)\n", what, op);
}

void t2_init(int w, int h)
{
    W = w; H = h;
    free(rbuf);
    rbuf = NULL;
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glPixelStorei(GL_PACK_ALIGNMENT, 4);
    glViewport(0, 0, w, h);
    glDisable(GL_DITHER);
}

void t2_reset(void)
{
    for (int k = 0; k < T2K_N; k++)
        for (int i = 1; i < T2_MAXOBJ; i++) {
            GLuint n = obj[k][i];
            if (!n) continue;
            switch (k) {
            case T2K_TEX: glDeleteTextures(1, &n); break;
            case T2K_BUF: glDeleteBuffers(1, &n); break;
            case T2K_SHADER: glDeleteShader(n); break;
            case T2K_PROG: glDeleteProgram(n); break;
            case T2K_FB: glDeleteFramebuffers(1, &n); break;
            case T2K_RB: glDeleteRenderbuffers(1, &n); break;
            }
            obj[k][i] = 0;
        }
    for (int i = 0; i < T2_MAXOBJ; i++) { free(uloc[i]); uloc[i] = NULL; }
    cur_prog = 0;
    glUseProgram(0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glBindRenderbuffer(GL_RENDERBUFFER, 0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    for (int i = 0; i < 8; i++) { glActiveTexture(GL_TEXTURE0 + i); glBindTexture(GL_TEXTURE_2D, 0); glBindTexture(GL_TEXTURE_CUBE_MAP, 0); }
    glActiveTexture(GL_TEXTURE0);
    for (int i = 0; i < 16; i++) glDisableVertexAttribArray(i);
    glDisable(GL_BLEND); glDisable(GL_DEPTH_TEST); glDisable(GL_CULL_FACE); glDisable(GL_SCISSOR_TEST);
    glDepthMask(GL_TRUE); glColorMask(1, 1, 1, 1);
    glViewport(0, 0, W, H);
    nerr = 0;
}

/* GL name of an ELF object (created on first use for the glGen* kinds) */
static GLuint name_of(int kind, uint32_t id)
{
    if (!id || id >= T2_MAXOBJ) return 0;
    GLuint *n = &obj[kind][id];
    if (!*n) {
        switch (kind) {
        case T2K_TEX: glGenTextures(1, n); break;
        case T2K_BUF: glGenBuffers(1, n); break;
        case T2K_FB: glGenFramebuffers(1, n); break;
        case T2K_RB: glGenRenderbuffers(1, n); break;
        case T2K_PROG: *n = glCreateProgram(); break;
        default: break;
        }
    }
    return *n;
}

static GLint loc_of(uint32_t id)
{
    if (!cur_prog || cur_prog >= T2_MAXOBJ || id >= T2_MAXUNI || !uloc[cur_prog]) return -1;
    return uloc[cur_prog][id];
}

static void check_shader(GLuint s, uint32_t id)
{
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024];
        glGetShaderInfoLog(s, sizeof log, NULL, log);
        fprintf(stderr, "t2: shader %u compile failed: %s\n", id, log);
        nerr++;
    }
}

static void check_program(GLuint p, uint32_t id)
{
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[1024];
        glGetProgramInfoLog(p, sizeof log, NULL, log);
        fprintf(stderr, "t2: program %u link failed: %s\n", id, log);
        nerr++;
    }
}

int t2_run(const uint32_t *w, uint32_t n, uint32_t *pix_out)
{
    uint32_t i = 0;
    int read = 0;
    while (i < n) {
        uint32_t h = w[i], op = TGP_OP(h), len = TGP_LEN(h);
        const uint32_t *a = w + i + 1;
        if (i + 1 + len > n) { errlog("truncated command", op); return -1; }
        i += 1 + len;
        switch (op) {
        case T2_BEGIN: break;
        case T2_VIEWPORT: glViewport(a[0], a[1], a[2], a[3]); break;
        case T2_SCISSOR: glScissor(a[0], a[1], a[2], a[3]); break;
        case T2_ENABLE: glEnable(a[0]); break;
        case T2_DISABLE: glDisable(a[0]); break;
        case T2_BLENDFUNC: glBlendFunc(a[0], a[1]); break;
        case T2_BLENDEQ: glBlendEquation(a[0]); break;
        case T2_DEPTHFUNC: glDepthFunc(a[0]); break;
        case T2_DEPTHMASK: glDepthMask(a[0]); break;
        case T2_CULLFACE: glCullFace(a[0]); break;
        case T2_FRONTFACE: glFrontFace(a[0]); break;
        case T2_COLORMASK: glColorMask(a[0], a[1], a[2], a[3]); break;
        case T2_CLEARCOLOR: glClearColor(fl(a[0]), fl(a[1]), fl(a[2]), fl(a[3])); break;
        case T2_CLEARDEPTH: glClearDepthf(fl(a[0])); break;
        case T2_CLEAR: glClear(a[0]); break;
        case T2_PIXELSTORE: glPixelStorei(a[0], a[1]); break;
        case T2_GEN:
            if (a[1] && a[1] < T2_MAXOBJ && a[0] < T2K_N) {
                if (a[0] == T2K_SHADER) { if (!obj[T2K_SHADER][a[1]]) obj[T2K_SHADER][a[1]] = glCreateShader(a[2]); }
                else name_of(a[0], a[1]);
            }
            break;
        case T2_DELETE:
            if (a[1] && a[1] < T2_MAXOBJ && a[0] < T2K_N && obj[a[0]][a[1]]) {
                GLuint nm = obj[a[0]][a[1]];
                switch (a[0]) {
                case T2K_TEX: glDeleteTextures(1, &nm); break;
                case T2K_BUF: glDeleteBuffers(1, &nm); break;
                case T2K_SHADER: glDeleteShader(nm); break;
                case T2K_PROG: glDeleteProgram(nm); free(uloc[a[1]]); uloc[a[1]] = NULL; if (cur_prog == a[1]) cur_prog = 0; break;
                case T2K_FB: glDeleteFramebuffers(1, &nm); break;
                case T2K_RB: glDeleteRenderbuffers(1, &nm); break;
                }
                obj[a[0]][a[1]] = 0;
            }
            break;
        case T2_ACTIVETEX: glActiveTexture(a[0]); break;
        case T2_BINDTEX: glBindTexture(a[0], name_of(T2K_TEX, a[1])); break;
        case T2_TEXPARAM: glTexParameteri(a[0], a[1], a[2]); break;
        case T2_TEXIMAGE:
            glTexImage2D(a[0], a[1], a[2], a[3], a[4], 0, a[5], a[6], a[7] ? (const void *)(a + 8) : NULL);
            break;
        case T2_TEXSUBIMAGE:
            glTexSubImage2D(a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], a + 9);
            break;
        case T2_GENMIPMAP: glGenerateMipmap(a[0]); break;
        case T2_COPYTEXSUB: glCopyTexSubImage2D(a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7]); break;
        case T2_BINDBUF: glBindBuffer(a[0], name_of(T2K_BUF, a[1])); break;
        case T2_BUFDATA: glBufferData(a[0], a[1], a[3] ? (const void *)(a + 4) : NULL, a[2]); break;
        case T2_BUFSUBDATA: glBufferSubData(a[0], a[1], a[2], a + 3); break;
        case T2_SHADERSRC: {
            GLuint s = a[0] < T2_MAXOBJ ? obj[T2K_SHADER][a[0]] : 0;
            const char *src = (const char *)(a + 2);
            if (s) glShaderSource(s, 1, &src, NULL);
            break;
        }
        case T2_COMPILE: {
            GLuint s = a[0] < T2_MAXOBJ ? obj[T2K_SHADER][a[0]] : 0;
            if (s) { glCompileShader(s); check_shader(s, a[0]); }
            break;
        }
        case T2_ATTACH:
            if (a[1] < T2_MAXOBJ && obj[T2K_SHADER][a[1]]) glAttachShader(name_of(T2K_PROG, a[0]), obj[T2K_SHADER][a[1]]);
            break;
        case T2_BINDATTR: glBindAttribLocation(name_of(T2K_PROG, a[0]), a[1], (const char *)(a + 2)); break;
        case T2_LINK: { GLuint p = name_of(T2K_PROG, a[0]); glLinkProgram(p); check_program(p, a[0]); break; }
        case T2_USEPROG: glUseProgram(name_of(T2K_PROG, a[0])); cur_prog = a[0] < T2_MAXOBJ ? a[0] : 0; break;
        case T2_UNILOC:
            if (a[0] && a[0] < T2_MAXOBJ && a[1] < T2_MAXUNI) {
                if (!uloc[a[0]]) {
                    uloc[a[0]] = malloc(T2_MAXUNI * sizeof(GLint));
                    for (int k = 0; k < T2_MAXUNI; k++) uloc[a[0]][k] = -1;
                }
                uloc[a[0]][a[1]] = glGetUniformLocation(name_of(T2K_PROG, a[0]), (const char *)(a + 2));
            }
            break;
        case T2_UNIFORM: {
            GLint l = loc_of(a[1]);
            GLsizei c = a[2];
            const void *d = a + 3;
            if (l < 0) break;
            switch (a[0]) {
            case T2U_1I: glUniform1iv(l, c, d); break;
            case T2U_2I: glUniform2iv(l, c, d); break;
            case T2U_3I: glUniform3iv(l, c, d); break;
            case T2U_4I: glUniform4iv(l, c, d); break;
            case T2U_1F: glUniform1fv(l, c, d); break;
            case T2U_2F: glUniform2fv(l, c, d); break;
            case T2U_3F: glUniform3fv(l, c, d); break;
            case T2U_4F: glUniform4fv(l, c, d); break;
            case T2U_M2: glUniformMatrix2fv(l, c, GL_FALSE, d); break;
            case T2U_M3: glUniformMatrix3fv(l, c, GL_FALSE, d); break;
            case T2U_M4: glUniformMatrix4fv(l, c, GL_FALSE, d); break;
            case T2U_M4T: glUniformMatrix4fv(l, c, GL_TRUE, d); break;
            }
            break;
        }
        case T2_ATTRIBPTR: glVertexAttribPointer(a[0], a[1], a[2], a[3], a[4], (const void *)(uintptr_t)a[5]); break;
        case T2_ATTRIBON: glEnableVertexAttribArray(a[0]); break;
        case T2_ATTRIBOFF: glDisableVertexAttribArray(a[0]); break;
        case T2_DRAWELEM: glDrawElements(a[0], a[1], a[2], (const void *)(uintptr_t)a[3]); break;
        case T2_DRAWELEM_I: glDrawElements(a[0], a[1], a[2], a + 4); break;
        case T2_DRAWARRAYS: glDrawArrays(a[0], a[1], a[2]); break;
        case T2_BINDFB: glBindFramebuffer(a[0], name_of(T2K_FB, a[1])); break;
        case T2_FBTEX: glFramebufferTexture2D(a[0], a[1], a[2], name_of(T2K_TEX, a[3]), a[4]); break;
        case T2_BINDRB: glBindRenderbuffer(a[0], name_of(T2K_RB, a[1])); break;
        case T2_RBSTORAGE: glRenderbufferStorage(a[0], a[1], a[2], a[3]); break;
        case T2_FBRB: glFramebufferRenderbuffer(a[0], a[1], a[2], name_of(T2K_RB, a[3])); break;
        case T2_READPIXELS:
            if (pix_out && len >= 5 && a[2] * a[3] <= (uint32_t)W * H && a[4] % 4 == 0 && a[4] / 4 + a[2] * a[3] <= (uint32_t)W * H) {
                glPixelStorei(GL_PACK_ALIGNMENT, 1);
                glReadPixels(a[0], a[1], a[2], a[3], GL_RGBA, GL_UNSIGNED_BYTE, pix_out + a[4] / 4);
                glPixelStorei(GL_PACK_ALIGNMENT, 4);
                read = 1;
            }
            break;
        case T2_LINEWIDTH: glLineWidth(fl(a[0])); break;
        case T2_POLYOFFSET: glPolygonOffset(fl(a[0]), fl(a[1])); break;
        case T2_RESET: t2_reset(); break;
        default: errlog("unknown op", op); return -1;
        }
        if (t2_verbose) {
            GLenum e = glGetError();
            if (e) { char m[48]; snprintf(m, sizeof m, "GL error 0x%04x", e); errlog(m, op); }
        }
    }
    if (!t2_verbose) {
        GLenum e = glGetError();
        if (e) { char m[48]; snprintf(m, sizeof m, "GL error 0x%04x in the job", e); errlog(m, 0); }
    }
    return read;
}

/* the frame (framebuffer 0, lower-left W x H) as 0x00RRGGBB, row 0 = top */
void t2_read(uint32_t *out)
{
    GLint fb = 0;
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &fb);
    if (fb) glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (!rbuf) rbuf = malloc((size_t)W * H * 4);
    glReadPixels(0, 0, W, H, GL_RGBA, GL_UNSIGNED_BYTE, rbuf);
    if (fb) glBindFramebuffer(GL_FRAMEBUFFER, fb);
    for (int y = 0; y < H; y++) {
        const uint32_t *s = rbuf + (size_t)(H - 1 - y) * W;
        uint32_t *d = out + (size_t)y * W;
        for (int x = 0; x < W; x++) {
            uint32_t c = s[x];   /* bytes r g b a */
            d[x] = (c & 0xFF) << 16 | (c & 0xFF00) | (c >> 16 & 0xFF);
        }
    }
}
