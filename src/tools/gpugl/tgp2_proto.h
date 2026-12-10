/* tgp2_proto.h — GLES 2 mode of the "Tux GPU" command stream (tgp_proto.h): an EL71 ELF's OpenGL ES 2.0 calls
 * (OpenLara, ../openlara/port/gpu2/gl2proxy.c), carried unchanged by the el71-native runner (dev/gpu.c only copies
 * bytes) and replayed one-to-one by the helper (port/gpu/gpu_replay2.c) in its GLES 2 context.
 * Copy in ../openlara/port/gpu2/tgp2_proto.h: keep identical.
 *
 * Mode: the helper answers the probe with version TGP2_VERSION (>= 2: it has a GLES 2 context as well; an older
 * helper answers 1 = GLES 1.1 streams only).  A job whose FIRST command is T2_BEGIN is a GLES 2 job (replayed in
 * the GLES 2 context); any other job is a GLES 1.1 job (tgp_proto.h ops < 0x40).  So Tux Racer and older ELFs are
 * unaffected.  Words, header (op << 24 | n) and floats as in tgp_proto.h.
 *
 * Objects (textures, buffers, shaders, programs, framebuffers, renderbuffers) are named by the ELF (1..T2_MAXOBJ-1,
 * one name space per kind); the helper maps them to GL names.  Uniform locations are ELF-side ids of the uniform's
 * NAME (T2_UNILOC tells the helper the name; the helper resolves it per program).  Queries are answered by the ELF
 * itself (link status = ok, framebuffer status = complete): errors appear in the helper's log.
 * T2_READPIXELS (glReadPixels, the only GPU->ELF read): the pixels (RGBA bytes, rows bottom-up as GL) go to byte
 * offset `offset` of the frame area instead of the frame; a job with T2_READPIXELS must be sent with
 * TGP_F_FRAME | TGP_F_SYNC, so the runner copies the area into req.out.  Several reads may be queued in one job
 * (each at its own offset, executed in stream order): one round trip for many 1x1 reads (OpenLara's ambient cubes). */
#ifndef TGP2_PROTO_H
#define TGP2_PROTO_H
#include <stdint.h>

#define TGP2_VERSION 2
#define T2_MAXOBJ    8192

enum {
    T2_BEGIN = 0x80,        /* version: first command of every GLES 2 job */
    T2_VIEWPORT,            /* x y w h */
    T2_SCISSOR,             /* x y w h */
    T2_ENABLE, T2_DISABLE,  /* cap */
    T2_BLENDFUNC,           /* s d */
    T2_BLENDEQ,             /* mode */
    T2_DEPTHFUNC, T2_DEPTHMASK, T2_CULLFACE, T2_FRONTFACE,
    T2_COLORMASK,           /* r g b a */
    T2_CLEARCOLOR,          /* 4 f */
    T2_CLEARDEPTH,          /* f */
    T2_CLEAR,               /* mask */
    T2_PIXELSTORE,          /* pname param */
    T2_GEN,                 /* kind id (shaders: kind T2K_SHADER + type in word 3; programs) */
    T2_DELETE,              /* kind id */
    T2_ACTIVETEX,           /* unit (GL_TEXTURE0 + i) */
    T2_BINDTEX,             /* target id */
    T2_TEXPARAM,            /* target pname param(i) */
    T2_TEXIMAGE,            /* target level ifmt w h fmt type bytes + data (bytes == 0: no data) */
    T2_TEXSUBIMAGE,         /* target level x y w h fmt type bytes + data */
    T2_GENMIPMAP,           /* target */
    T2_COPYTEXSUB,          /* target level xoff yoff x y w h */
    T2_BINDBUF,             /* target id */
    T2_BUFDATA,             /* target size usage bytes + data (bytes == 0: no data) */
    T2_BUFSUBDATA,          /* target offset bytes + data */
    T2_SHADERSRC,           /* shader bytes + text (NUL-terminated) */
    T2_COMPILE,             /* shader */
    T2_ATTACH,              /* program shader */
    T2_BINDATTR,            /* program index + name (NUL-terminated) */
    T2_LINK,                /* program */
    T2_USEPROG,             /* program */
    T2_UNILOC,              /* program loc + name: loc is the ELF's id of this uniform name */
    T2_UNIFORM,             /* kind loc count + data words (T2U_*) */
    T2_ATTRIBPTR,           /* index size type normalized stride offset (in the bound ARRAY_BUFFER) */
    T2_ATTRIBON, T2_ATTRIBOFF, /* index */
    T2_DRAWELEM,            /* mode count type offset (in the bound ELEMENT_ARRAY_BUFFER) */
    T2_DRAWELEM_I,          /* mode count type bytes + indices inline (no element buffer bound) */
    T2_DRAWARRAYS,          /* mode first count */
    T2_BINDFB,              /* target id (0 = the frame) */
    T2_FBTEX,               /* target attachment textarget texture level */
    T2_BINDRB,              /* target id */
    T2_RBSTORAGE,           /* target ifmt w h */
    T2_FBRB,                /* target attachment rbtarget rb */
    T2_READPIXELS,          /* x y w h offset (RGBA / UNSIGNED_BYTE into the frame area at byte offset): see above */
    T2_LINEWIDTH,           /* f */
    T2_POLYOFFSET,          /* factor units (f) */
    T2_RESET,               /* forget every object (new ELF session) */
    T2_NOPS
};

/* object kinds */
enum { T2K_TEX, T2K_BUF, T2K_SHADER, T2K_PROG, T2K_FB, T2K_RB, T2K_N };
/* uniform kinds */
enum { T2U_1I, T2U_1F, T2U_2F, T2U_3F, T2U_4F, T2U_M4, T2U_M4T, T2U_2I, T2U_3I, T2U_4I, T2U_M2, T2U_M3 };

#define T2_MAXUNI 256       /* uniform name ids 0..255 */

#endif
