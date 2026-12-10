/* dev/rsvc_cpu.c — runner services, compute primitives (rsvc_proto.h 0x500..0x5F1).
 *
 * The runner's own code on the A53 (ARMv7 + NEON-capable libc), never ELF code on a host thread.  Why each one:
 *  - MEMCPY / MEMSET: ELFs are built for ARMv5 (no NEON, word copies); glibc's NEON copy moves a 300 KB frame or
 *    a level buffer several times faster.  Synchronous only (they are memory-bound and short).
 *  - SHA-256 (one-shot + incremental): TLS handshakes / certificate checks, package checks; BearSSL sha2small.
 *  - AEAD: ChaCha20-Poly1305 (RFC 8439) and AES-GCM: the two TLS 1.2/1.3 record ciphers (BearSSL chacha20_ct +
 *    poly1305_ctmul, aes_ct + ghash_ctmul32 — constant-time, no tables).
 *  - INFLATE (raw / zlib / gzip): HTTP gzip, PNG, zip archives — our own puff-style decoder (rsvc_inflate.c).
 *  - X25519 and ECDSA P-256 verify: the expensive asymmetric steps of a TLS handshake (mbedTLS on a real EL71:
 *    ~200 ms per X25519); BearSSL ec_c25519_m31 / ec_p256_m31 + ecdsa_i31_vrfy_raw.
 * Async (SUBMIT / JOB_POLL): one worker thread "rsvc-cpu" (created on the first SUBMIT), so the ELF / firmware
 * thread keeps running.  The worker NEVER touches guest memory: SUBMIT copies every input into host memory, the
 * worker writes host buffers, and JOB_POLL (thread F) copies the results back after checking the ELF buffers again
 * (an ELF that freed its buffer meanwhile gets -EFAULT, the runner is unaffected).  At most RSVC_JOBS jobs and
 * 64 MB of job memory; finished jobs nobody polls are dropped after 60 s. */
#define _GNU_SOURCE
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "bearssl.h"
#include "ipc.h"
#include "log.h"
#include "rsvc.h"

#define RSVC_JOBS 8
#define BIG_MAX (16u << 20)            /* AEAD data / inflate in+out per call */
#define JOB_MEM_MAX (64u << 20)

typedef struct job {
    uint32_t op;
    uint32_t guest;                     /* ELF rsvc_job_t address (async), 0 = synchronous */
    uint32_t id;
    int state;                          /* 0 free, 1 queued/running, 2 done */
    int32_t result;
    uint32_t us;
    uint64_t done_ms;
    /* inputs / outputs, host copies */
    uint8_t *buf;                       /* AEAD data / inflate input */
    uint32_t len;
    uint8_t *obuf;                      /* inflate output */
    uint32_t ocap, olen, used;
    uint8_t key[32], iv[64], tag[16], small[3][136];
    uint32_t key_len, iv_len, aad_len, fmt, alg, enc;
    uint8_t *aad;
    uint32_t g_out[3];                  /* ELF addresses to write back: X25519 out / AEAD data, tag / inflate out, struct */
    size_t mem;
} job_t;

static job_t jobs[RSVC_JOBS];
static uint32_t next_id = 1;
static size_t job_mem;
static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cv = PTHREAD_COND_INITIALIZER;
static bool worker_up;
static uint64_t st_sync[0x40], st_async, st_us_sum;

unsigned rsvc_cpu_max_jobs(void) { return RSVC_JOBS; }

static uint64_t now_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000ull + (uint64_t)t.tv_nsec / 1000u;
}

static const uint8_t *G(uint32_t a) { return (const uint8_t *)(uintptr_t)a; }

/* ---- the primitives on host memory (any thread) ---- */
static int32_t do_x25519(job_t *j)
{
    /* RFC 7748: little-endian scalar; BearSSL takes it big-endian and clamps it itself */
    uint8_t k[32], u[32];
    for (int i = 0; i < 32; i++) k[i] = j->small[1][31 - i];
    memcpy(u, j->small[2], 32);
    u[31] &= 0x7F;                      /* RFC 7748 5: mask the unused top bit of u */
    if (!br_ec_c25519_m31.mul(u, 32, k, 32, BR_EC_curve25519)) return -RSVC_EINVAL;
    memcpy(j->small[0], u, 32);
    uint8_t z = 0;
    for (int i = 0; i < 32; i++) z |= u[i];
    return z ? 0 : -RSVC_EINVAL;
}

static int32_t do_p256(job_t *j)
{
    br_ec_public_key pk = { BR_EC_secp256r1, j->small[1], j->key_len };
    return br_ecdsa_i31_vrfy_raw(&br_ec_p256_m31, j->small[0], j->iv_len, &pk, j->small[2], j->len) ? 1 : 0;
}

static int32_t do_aead(job_t *j)
{
    uint8_t tag[16];
    if (j->alg == RSVC_AEAD_CHACHA20_POLY1305) {
        br_poly1305_ctmul_run(j->key, j->iv, j->buf, j->len, j->aad, j->aad_len, tag, br_chacha20_ct_run, (int)j->enc);
    } else {
        br_aes_ct_ctr_keys ctr;
        br_gcm_context gc;
        br_aes_ct_ctr_init(&ctr, j->key, j->key_len);
        br_gcm_init(&gc, &ctr.vtable, br_ghash_ctmul32);
        br_gcm_reset(&gc, j->iv, j->iv_len);
        br_gcm_aad_inject(&gc, j->aad, j->aad_len);
        br_gcm_flip(&gc);
        br_gcm_run(&gc, (int)j->enc, j->buf, j->len);
        br_gcm_get_tag(&gc, tag);
    }
    if (j->enc) { memcpy(j->tag, tag, 16); return 0; }
    uint8_t d = 0;
    for (int i = 0; i < 16; i++) d |= tag[i] ^ j->tag[i];
    return d ? -RSVC_EBADMSG : 0;
}

static int32_t do_inflate(job_t *j)
{
    return rsvc_inflate(j->buf, j->len, j->obuf, j->ocap, (int)j->fmt, &j->olen, &j->used);
}

static void run(job_t *j)
{
    uint64_t t0 = now_us();
    switch (j->op) {
    case RSVC_CPU_X25519: j->result = do_x25519(j); break;
    case RSVC_CPU_P256_VERIFY: j->result = do_p256(j); break;
    case RSVC_CPU_AEAD: j->result = do_aead(j); break;
    case RSVC_CPU_INFLATE: j->result = do_inflate(j); break;
    default: j->result = -RSVC_ENOSYS;
    }
    j->us = (uint32_t)(now_us() - t0);
}

/* ---- guest <-> job (thread F) ---- */
static void job_free(job_t *j)
{
    free(j->buf);
    free(j->obuf);
    free(j->aad);
    job_mem -= j->mem;
    memset(j, 0, sizeof *j);
}

/* read the op's inputs from the ELF into j (a1..a3 = the op's arguments).  0 / -errno */
static int32_t load(job_t *j, uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3)
{
    j->op = op;
    switch (op) {
    case RSVC_CPU_X25519:
        if (!rsvc_wr(a1, 32) || !rsvc_rd(a2, 32) || (a3 && !rsvc_rd(a3, 32))) return -RSVC_EFAULT;
        memcpy(j->small[1], G(a2), 32);
        if (a3) memcpy(j->small[2], G(a3), 32);
        else { memset(j->small[2], 0, 32); j->small[2][0] = 9; }
        j->g_out[0] = a1;
        return 0;
    case RSVC_CPU_P256_VERIFY: {
        if (!rsvc_rd(a1, sizeof(rsvc_ecdsa_t))) return -RSVC_EFAULT;
        rsvc_ecdsa_t e;
        memcpy(&e, G(a1), sizeof e);
        if (!e.hash_len || e.hash_len > 64 || e.pub_len != 65 || e.sig_len != 64) return -RSVC_EINVAL;
        if (!rsvc_rd(e.hash, e.hash_len) || !rsvc_rd(e.pub, e.pub_len) || !rsvc_rd(e.sig, e.sig_len)) return -RSVC_EFAULT;
        memcpy(j->small[0], G(e.hash), e.hash_len);
        memcpy(j->small[1], G(e.pub), e.pub_len);
        memcpy(j->small[2], G(e.sig), e.sig_len);
        j->iv_len = e.hash_len, j->key_len = e.pub_len, j->len = e.sig_len;
        return 0;
    }
    case RSVC_CPU_AEAD: {
        if (!rsvc_rd(a1, sizeof(rsvc_aead_t))) return -RSVC_EFAULT;
        rsvc_aead_t a;
        memcpy(&a, G(a1), sizeof a);
        if (a.alg == RSVC_AEAD_CHACHA20_POLY1305) { if (a.key_len != 32 || a.iv_len != 12) return -RSVC_EINVAL; }
        else if (a.alg == RSVC_AEAD_AES_GCM) {
            if ((a.key_len != 16 && a.key_len != 24 && a.key_len != 32) || !a.iv_len || a.iv_len > sizeof j->iv) return -RSVC_EINVAL;
        } else return -RSVC_EINVAL;
        if (a.data_len > BIG_MAX || a.aad_len > BIG_MAX) return -RSVC_EINVAL;
        if (!rsvc_rd(a.key, a.key_len) || !rsvc_rd(a.iv, a.iv_len) || !rsvc_rd(a.aad, a.aad_len) ||
            !rsvc_wr(a.data, a.data_len) || (a.encrypt ? !rsvc_wr(a.tag, 16) : !rsvc_rd(a.tag, 16)))
            return -RSVC_EFAULT;
        if (job_mem + a.data_len + a.aad_len > JOB_MEM_MAX) return -RSVC_ENOMEM;
        j->buf = malloc(a.data_len ? a.data_len : 1);
        j->aad = malloc(a.aad_len ? a.aad_len : 1);
        if (!j->buf || !j->aad) return -RSVC_ENOMEM;
        j->mem = a.data_len + a.aad_len;
        job_mem += j->mem;
        memcpy(j->key, G(a.key), a.key_len);
        memcpy(j->iv, G(a.iv), a.iv_len);
        memcpy(j->aad, G(a.aad), a.aad_len);
        memcpy(j->buf, G(a.data), a.data_len);
        if (!a.encrypt) memcpy(j->tag, G(a.tag), 16);
        j->key_len = a.key_len, j->iv_len = a.iv_len, j->aad_len = a.aad_len, j->len = a.data_len;
        j->alg = a.alg, j->enc = a.encrypt ? 1 : 0;
        j->g_out[0] = a.data, j->g_out[1] = a.tag;
        return 0;
    }
    case RSVC_CPU_INFLATE: {
        if (!rsvc_wr(a1, sizeof(rsvc_inflate_t))) return -RSVC_EFAULT;
        rsvc_inflate_t z;
        memcpy(&z, G(a1), sizeof z);
        if (z.in_len > BIG_MAX || z.out_cap > BIG_MAX || z.format > RSVC_INFLATE_GZIP) return -RSVC_EINVAL;
        if (!rsvc_rd(z.in, z.in_len) || !rsvc_wr(z.out, z.out_cap)) return -RSVC_EFAULT;
        if (job_mem + z.in_len + z.out_cap > JOB_MEM_MAX) return -RSVC_ENOMEM;
        j->buf = malloc(z.in_len ? z.in_len : 1);
        j->obuf = malloc(z.out_cap ? z.out_cap : 1);
        if (!j->buf || !j->obuf) return -RSVC_ENOMEM;
        j->mem = z.in_len + z.out_cap;
        job_mem += j->mem;
        memcpy(j->buf, G(z.in), z.in_len);
        j->len = z.in_len, j->ocap = z.out_cap, j->fmt = z.format;
        j->g_out[0] = z.out, j->g_out[2] = a1;
        return 0;
    }
    }
    return -RSVC_ENOSYS;
}

/* write the results of a finished job back to the ELF (checked again: the ELF may have freed its buffers) */
static int32_t store(job_t *j)
{
    int32_t r = j->result;
    switch (j->op) {
    case RSVC_CPU_X25519:
        if (!rsvc_wr(j->g_out[0], 32)) return -RSVC_EFAULT;
        if (r == 0) memcpy((void *)(uintptr_t)j->g_out[0], j->small[0], 32);
        return r;
    case RSVC_CPU_AEAD:
        if (r) return r;                               /* open failed: ELF data untouched */
        if (!rsvc_wr(j->g_out[0], j->len) || (j->enc && !rsvc_wr(j->g_out[1], 16))) return -RSVC_EFAULT;
        memcpy((void *)(uintptr_t)j->g_out[0], j->buf, j->len);
        if (j->enc) memcpy((void *)(uintptr_t)j->g_out[1], j->tag, 16);
        return 0;
    case RSVC_CPU_INFLATE: {
        if (!rsvc_wr(j->g_out[2], sizeof(rsvc_inflate_t)) || !rsvc_wr(j->g_out[0], j->olen)) return -RSVC_EFAULT;
        memcpy((void *)(uintptr_t)j->g_out[0], j->obuf, j->olen);
        rsvc_inflate_t *z = (rsvc_inflate_t *)(uintptr_t)j->g_out[2];
        z->out_len = j->olen;
        z->in_used = j->used;
        return r;
    }
    }
    return r;
}

static void *worker(void *arg)
{
    (void)arg;
    pthread_mutex_lock(&mu);
    for (;;) {
        job_t *j = NULL;
        uint32_t best = 0;
        for (int i = 0; i < RSVC_JOBS; i++)            /* oldest queued first */
            if (jobs[i].state == 1 && (!j || jobs[i].id - best > 0x80000000u)) j = &jobs[i], best = jobs[i].id;
        if (!j) { pthread_cond_wait(&cv, &mu); continue; }
        j->state = 3;                                  /* running: thread F does not touch it */
        pthread_mutex_unlock(&mu);
        run(j);
        pthread_mutex_lock(&mu);
        j->done_ms = now_us() / 1000u;
        j->state = 2;
    }
    return NULL;
}

static int32_t submit(uint32_t ga)
{
    if (!rsvc_wr(ga, sizeof(rsvc_job_t))) return -RSVC_EFAULT;
    rsvc_job_t g;
    memcpy(&g, G(ga), sizeof g);
    if (g.op != RSVC_CPU_X25519 && g.op != RSVC_CPU_P256_VERIFY && g.op != RSVC_CPU_AEAD && g.op != RSVC_CPU_INFLATE)
        return -RSVC_EINVAL;
    pthread_mutex_lock(&mu);
    uint64_t t = now_us() / 1000u;
    job_t *j = NULL;
    for (int i = 0; i < RSVC_JOBS; i++) {
        if (jobs[i].state == 2 && t - jobs[i].done_ms > 60000) {
            LOGW("rsvc", "cpu: job %u (op %#x) finished 60 s ago and nobody asked: dropped", jobs[i].id, jobs[i].op);
            job_free(&jobs[i]);
        }
        if (jobs[i].state == 2 && jobs[i].guest == ga) job_free(&jobs[i]);   /* the ELF reuses its job struct */
        if (!jobs[i].state && !j) j = &jobs[i];
    }
    pthread_mutex_unlock(&mu);
    for (int i = 0; i < RSVC_JOBS; i++)                /* the same struct must not be in flight twice */
        if (jobs[i].state && jobs[i].guest == ga) return -RSVC_EBUSY;
    if (!j) return -RSVC_EBUSY;
    int32_t r = load(j, g.op, g.a[0], g.a[1], g.a[2]);
    if (r) { job_free(j); return r; }
    if (!worker_up) {
        if (ipc_spawn("rsvc-cpu", worker, NULL)) { job_free(j); return -RSVC_ENOMEM; }
        worker_up = true;
        LOGI("rsvc", "cpu: worker thread started");
    }
    j->guest = ga;
    if (++next_id == 0) next_id = 1;
    j->id = next_id;
    rsvc_job_t *gj = (rsvc_job_t *)(uintptr_t)ga;
    gj->id = j->id;
    gj->result = -RSVC_EAGAIN;
    pthread_mutex_lock(&mu);
    j->state = 1;
    pthread_cond_signal(&cv);
    pthread_mutex_unlock(&mu);
    st_async++;
    return 0;
}

static int32_t job_poll(uint32_t ga)
{
    if (!rsvc_wr(ga, sizeof(rsvc_job_t))) return -RSVC_EFAULT;
    rsvc_job_t *gj = (rsvc_job_t *)(uintptr_t)ga;
    uint32_t id = gj->id;
    job_t *j = NULL;
    for (int i = 0; i < RSVC_JOBS; i++) if (jobs[i].state && jobs[i].id == id && jobs[i].guest == ga) j = &jobs[i];
    if (!j) return -RSVC_EINVAL;
    pthread_mutex_lock(&mu);
    int s = j->state;
    pthread_mutex_unlock(&mu);
    if (s != 2) return -RSVC_EAGAIN;
    int32_t r = store(j);
    if (rsvc_wr(ga, sizeof(rsvc_job_t))) { gj->result = r; gj->host_us = j->us; }
    st_us_sum += j->us;
    pthread_mutex_lock(&mu);
    job_free(j);
    pthread_mutex_unlock(&mu);
    return r;
}

/* ---- SHA-256 context kept in ELF memory: its vtable pointer is rewritten on every use, never trusted ---- */
static int32_t sha_ctx(uint32_t a, br_sha256_context *c)
{
    if (!rsvc_wr(a, sizeof(rsvc_sha256_ctx_t))) return -RSVC_EFAULT;
    memcpy(c, G(a), sizeof *c);
    c->vtable = &br_sha256_vtable;
    return 0;
}
_Static_assert(sizeof(br_sha256_context) <= sizeof(rsvc_sha256_ctx_t), "sha256 ctx");

void rsvc_cpu_call(cpu_regs_t *r)
{
    uint32_t op = r->r[0], a1 = r->r[1], a2 = r->r[2], a3 = r->r[3];
    int32_t ret = 0;
    st_sync[op & 0x3F]++;
    switch (op) {
    case RSVC_CPU_MEMCPY:
        if (!rsvc_wr(a1, a3) || !rsvc_rd(a2, a3)) { ret = -RSVC_EFAULT; break; }
        memmove((void *)(uintptr_t)a1, G(a2), a3);
        break;
    case RSVC_CPU_MEMSET:
        if (!rsvc_wr(a1, a3)) { ret = -RSVC_EFAULT; break; }
        memset((void *)(uintptr_t)a1, (int)(a2 & 0xFF), a3);
        break;
    case RSVC_CPU_SHA256: {
        if (!rsvc_rd(a1, a2) || !rsvc_wr(a3, 32)) { ret = -RSVC_EFAULT; break; }
        br_sha256_context c;
        br_sha256_init(&c);
        br_sha256_update(&c, G(a1), a2);
        uint8_t o[32];
        br_sha256_out(&c, o);
        memcpy((void *)(uintptr_t)a3, o, 32);
        break;
    }
    case RSVC_CPU_SHA256_INIT: {
        if (!rsvc_wr(a1, sizeof(rsvc_sha256_ctx_t))) { ret = -RSVC_EFAULT; break; }
        br_sha256_context c;
        br_sha256_init(&c);
        memcpy((void *)(uintptr_t)a1, &c, sizeof c);
        break;
    }
    case RSVC_CPU_SHA256_ADD: {
        br_sha256_context c;
        if ((ret = sha_ctx(a1, &c))) break;
        if (!rsvc_rd(a2, a3)) { ret = -RSVC_EFAULT; break; }
        br_sha256_update(&c, G(a2), a3);
        memcpy((void *)(uintptr_t)a1, &c, sizeof c);
        break;
    }
    case RSVC_CPU_SHA256_END: {
        br_sha256_context c;
        if ((ret = sha_ctx(a1, &c))) break;
        if (!rsvc_wr(a2, 32)) { ret = -RSVC_EFAULT; break; }
        uint8_t o[32];
        br_sha256_out(&c, o);
        memcpy((void *)(uintptr_t)a2, o, 32);
        break;
    }
    case RSVC_CPU_AEAD:
    case RSVC_CPU_INFLATE:
    case RSVC_CPU_X25519:
    case RSVC_CPU_P256_VERIFY: {
        static job_t j;                                 /* synchronous: thread F only */
        memset(&j, 0, sizeof j);
        ret = load(&j, op, a1, a2, a3);
        if (!ret) {
            run(&j);
            ret = store(&j);
        }
        free(j.buf); free(j.obuf); free(j.aad);
        job_mem -= j.mem;
        break;
    }
    case RSVC_CPU_SUBMIT: ret = submit(a1); break;
    case RSVC_CPU_JOB_POLL: ret = job_poll(a1); break;
    default: ret = -RSVC_ENOSYS;
    }
    r->r[0] = (uint32_t)ret;
}

void rsvc_cpu_fini(void)
{
    uint64_t n = 0;
    for (int i = 0; i < 0x40; i++) n += st_sync[i];
    if (n)
        LOGI("rsvc", "cpu: %llu calls (memcpy %llu, memset %llu, sha256 %llu, aead %llu, inflate %llu, x25519 %llu, p256 %llu), "
             "%llu async jobs (avg %.2f ms worker time)", (unsigned long long)n, (unsigned long long)st_sync[0],
             (unsigned long long)st_sync[1], (unsigned long long)(st_sync[2] + st_sync[3] + st_sync[4] + st_sync[5]),
             (unsigned long long)st_sync[0x10], (unsigned long long)st_sync[0x20], (unsigned long long)st_sync[0x30],
             (unsigned long long)st_sync[0x31], (unsigned long long)st_async, st_async ? st_us_sum / 1e3 / st_async : 0.0);
}
