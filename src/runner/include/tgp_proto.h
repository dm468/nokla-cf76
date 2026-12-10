/* copy of tuxracer port/gpu/tgp_proto.h (keep identical) */
/* tgp_proto.h — "Tux GPU" GL command stream: an EL71 ELF's OpenGL 1.1 calls (Tux Racer's subset), serialised by
 * the ELF (port/gpu/glproxy.c), carried by the el71-native runner (runner dev/gpu.c) to an Android helper process
 * (port/gpu/gpugl.c) that replays it on GLES 1.1 (Adreno) and returns the frame.  Shared by all three.
 *
 * Stream: 32-bit little-endian words.  Every command = header word (op << 24 | n) + n payload words.  Floats are
 * IEEE bits.  No pointers: vertex data, texture pixels and lists travel inline, so the stream is position
 * independent (ELF heap -> runner -> shared memory -> helper).
 *
 * ELF <-> runner: swilib entry TGP_SWI (an empty entry of the EL71 library table; the runner points it at an HLE
 * slot only when the GPU helper exists).  Probe: entry value within the HLE slot page 0x0F000000..0x0F000FFF (on a
 * real EL71 it is empty / elsewhere -> TinyGL).  Call: uint32_t fn(uint32_t op, tgp_req_t *req). */
#ifndef TGP_PROTO_H
#define TGP_PROTO_H
#include <stdint.h>

#define TGP_SWI       0x3F7u
#define TGP_SLOT_LO   0x0F000000u
#define TGP_SLOT_HI   0x0F001000u
#define TGP_VERSION   1

/* runner call ops (r0) */
enum { TGP_CALL_PROBE = 0, TGP_CALL_SUBMIT = 1, TGP_CALL_CLOSE = 2 };

/* submit flags */
#define TGP_F_FRAME 1u      /* the chunk ends a frame: helper reads the picture back */
#define TGP_F_SYNC  2u      /* wait for this frame (else the previous frame is returned: one frame of latency) */
#define TGP_F_CLOSE 4u      /* helper releases its EGL context after this job (ELF exit) */

typedef struct {
    uint32_t version;       /* in: TGP_VERSION; probe out: helper's version */
    uint32_t w, h;          /* in (probe): frame size */
    uint32_t buf;           /* in (submit): stream address (ELF memory) */
    uint32_t len;           /* in (submit): stream length in bytes (multiple of 4) */
    uint32_t flags;         /* in (submit): TGP_F_* */
    uint32_t out;           /* in (submit): frame buffer, w*h 0x00RRGGBB, row 0 = top */
    uint32_t stat[4];       /* out: [0] helper replay us of the last finished job, [1] readback us, [2] frames, [3] err */
    char info[64];          /* out (probe): GL_RENDERER */
} tgp_req_t;

/* return of SUBMIT: 1 = a frame was written to out, 0 = no frame yet, < 0 (as int32) = GPU path failed */

/* ---- stream ops ---- */
enum {
    TGP_NOP = 0,
    TGP_ENABLE, TGP_DISABLE,            /* cap */
    TGP_SHADEMODEL, TGP_DEPTHMASK, TGP_DEPTHFUNC, TGP_CULLFACE, TGP_FRONTFACE,
    TGP_BLENDFUNC,                      /* s d */
    TGP_ALPHAFUNC,                      /* func ref(f) */
    TGP_MATRIXMODE, TGP_LOADIDENTITY, TGP_PUSHMATRIX, TGP_POPMATRIX,
    TGP_TRANSLATE, TGP_ROTATE, TGP_SCALE, /* 3 f / 4 f / 3 f */
    TGP_MULTMATRIX, TGP_LOADMATRIX,     /* 16 f */
    TGP_ORTHO, TGP_FRUSTUM,             /* 6 f */
    TGP_VIEWPORT,                       /* x y w h in frame pixels (GL: y from the bottom) */
    TGP_CLEARCOLOR, TGP_CLEAR,          /* 4 f / mask */
    TGP_LIGHTF, TGP_LIGHTFV,            /* light pname v / light pname 4f */
    TGP_LIGHTMODELFV, TGP_LIGHTMODELI,  /* pname 4f / pname i */
    TGP_MATERIALF, TGP_MATERIALFV,      /* face pname v / face pname 4f */
    TGP_FOGF, TGP_FOGFV, TGP_FOGI,      /* pname f / pname 4f / pname i */
    TGP_TEXENV,                         /* pname param(i) */
    TGP_TEXPARAM,                       /* pname param(i) */
    TGP_TEXGENMODE,                     /* coord mode */
    TGP_TEXGENPLANE,                    /* coord 4f (OBJECT_PLANE) */
    TGP_BINDTEX,                        /* id */
    TGP_TEXIMAGE,                       /* w h format(GL_RGB/RGBA/LUMINANCE/LUMINANCE_ALPHA) + w*h*bpp bytes (padded) */
    TGP_DELTEX,                         /* id */
    TGP_PRIM,                           /* mode count + count * tgp_vtx_t */
    TGP_PRIMIDX,                        /* mode nvtx nidx + nvtx * tgp_vtx_t + nidx u16 (padded) */
    TGP_LISTDEF,                        /* id + the list's own stream */
    TGP_CALLLIST,                       /* id */
    TGP_STENCILFUNC, TGP_STENCILOP, TGP_CLEARSTENCIL,
    TGP_COLORMASK,                      /* r g b a */
    TGP_POLYOFFSET,                     /* factor units (f) */
    TGP_RESET,                          /* forget textures and lists (new ELF session) */
    TGP_NOPS
};

#define TGP_PRIM_CM 0x10000u     /* TGP_PRIM mode flag: vertex colours are the material (GL_COLOR_MATERIAL) */
#define TGP_HDR(op, n) (((uint32_t)(op) << 24) | (uint32_t)(n))
#define TGP_OP(h)      ((h) >> 24)
#define TGP_LEN(h)     ((h) & 0xFFFFFFu)

/* one vertex with every attribute (immediate mode carries the current colour / normal / texcoord) */
typedef struct {
    float x, y, z;
    float nx, ny, nz;
    float s, t;
    uint32_t rgba;          /* bytes r, g, b, a in memory order (GL_UNSIGNED_BYTE colour array layout) */
} tgp_vtx_t;
#define TGP_VTX_WORDS 9

/* ---- runner <-> helper shared memory (memfd, mapped by both) ---- */
#define TGP_SHM_MAGIC 0x54475031u           /* "TGP1" */
#define TGP_CMD_MAX   (8u << 20)            /* command area */
#define TGP_OUT_MAX   (640u * 480u * 4u)    /* frame area (0x00RRGGBB) */
typedef struct {
    uint32_t magic, version;
    uint32_t w, h;                          /* frame size (set at probe) */
    uint32_t len, flags;                    /* job: stream length, TGP_F_* */
    uint32_t seq;                           /* job number (runner) */
    uint32_t done;                          /* last finished job (helper) */
    uint32_t frame_seq;                     /* job whose picture is in the out area */
    uint32_t err;                           /* helper: nonzero = broken (GL error / no context) */
    uint32_t us_replay, us_read, frames;
    char info[64];
    uint32_t pad[64 - 13 - 16];
} tgp_shm_hdr_t;
#define TGP_SHM_CMD   4096u
#define TGP_SHM_OUT   (TGP_SHM_CMD + TGP_CMD_MAX)
#define TGP_SHM_SIZE  (TGP_SHM_OUT + TGP_OUT_MAX)
/* control socket (runner <-> helper, SOCK_STREAM): runner writes 4-byte job seq ('P' probe: w,h in the header;
 * helper answers with the seq when the job is done; 0xFFFFFFFF = fatal) */

#endif
