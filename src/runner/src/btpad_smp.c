/* btpad_smp.c — LE Secure Connections crypto for the gamepad pairing (btpad.h): AES-CMAC (RFC 4493) over the
 * AES-128 of dev/btpad.c, the SMP functions f4 / f5 / f6 (Core Vol 3 Part H 2.2.6-2.2.8) and P-256 ECDH (BearSSL
 * ec_p256_m31).  All values are MSB first here, as in the spec text; the SMP PDUs carry them LSB first (btpad.c
 * reverses at the boundary). */
#include <string.h>
#include "bearssl_ec.h"
#include "btpad.h"

static void dbl(uint8_t *b)
{
    uint8_t c = b[0] & 0x80;
    for (int i = 0; i < 15; i++) b[i] = (uint8_t)(b[i] << 1 | b[i + 1] >> 7);
    b[15] = (uint8_t)(b[15] << 1);
    if (c) b[15] ^= 0x87;
}

void btpad_cmac(const uint8_t key[16], const uint8_t *m, unsigned n, uint8_t out[16])
{
    uint8_t z[16] = { 0 }, k1[16], k2[16], x[16] = { 0 }, y[16];
    btpad_aes128(key, z, k1);
    dbl(k1);
    memcpy(k2, k1, 16);
    dbl(k2);
    unsigned nb = n ? (n + 15) / 16 : 1;
    bool full = n && n % 16 == 0;
    for (unsigned b = 0; b < nb; b++) {
        const uint8_t *p = m + 16 * b;
        if (b + 1 < nb) {
            for (int i = 0; i < 16; i++) y[i] = x[i] ^ p[i];
        } else {
            uint8_t last[16] = { 0 };
            unsigned l = n - 16 * b;
            memcpy(last, p, l);
            if (full) for (int i = 0; i < 16; i++) last[i] ^= k1[i];
            else { last[l] = 0x80; for (int i = 0; i < 16; i++) last[i] ^= k2[i]; }
            for (int i = 0; i < 16; i++) y[i] = x[i] ^ last[i];
        }
        btpad_aes128(key, y, x);
    }
    memcpy(out, x, 16);
}

void btpad_f4(const uint8_t u[32], const uint8_t v[32], const uint8_t x[16], uint8_t z, uint8_t out[16])
{
    uint8_t m[65];
    memcpy(m, u, 32);
    memcpy(m + 32, v, 32);
    m[64] = z;
    btpad_cmac(x, m, 65, out);
}

void btpad_f5(const uint8_t w[32], const uint8_t n1[16], const uint8_t n2[16], const uint8_t a1[7], const uint8_t a2[7],
              uint8_t mackey[16], uint8_t ltk[16])
{
    static const uint8_t salt[16] = { 0x6c,0x88,0x83,0x91,0xaa,0xf5,0xa5,0x38,0x60,0x37,0x0b,0xdb,0x5a,0x60,0x83,0xbe };
    uint8_t t[16], m[53];
    btpad_cmac(salt, w, 32, t);
    m[0] = 0;
    m[1] = 0x62; m[2] = 0x74; m[3] = 0x6c; m[4] = 0x65;      /* "btle" */
    memcpy(m + 5, n1, 16);
    memcpy(m + 21, n2, 16);
    memcpy(m + 37, a1, 7);
    memcpy(m + 44, a2, 7);
    m[51] = 0x01; m[52] = 0x00;                               /* length 256 */
    btpad_cmac(t, m, 53, mackey);
    m[0] = 1;
    btpad_cmac(t, m, 53, ltk);
}

void btpad_f6(const uint8_t w[16], const uint8_t n1[16], const uint8_t n2[16], const uint8_t r[16], const uint8_t io[3],
              const uint8_t a1[7], const uint8_t a2[7], uint8_t out[16])
{
    uint8_t m[65];
    memcpy(m, n1, 16);
    memcpy(m + 16, n2, 16);
    memcpy(m + 32, r, 16);
    memcpy(m + 48, io, 3);
    memcpy(m + 51, a1, 7);
    memcpy(m + 58, a2, 7);
    btpad_cmac(w, m, 65, out);
}

/* private key (32 bytes, MSB first, 1 <= k < n) -> public X || Y (MSB first) */
int btpad_p256_pub(const uint8_t priv[32], uint8_t pub[64])
{
    uint8_t r[65];
    if (br_ec_p256_m31.mulgen(r, priv, 32, BR_EC_secp256r1) != 65) return 0;
    memcpy(pub, r + 1, 64);
    return 1;
}

/* DHKey = x(priv * peer); 0 when the peer's point is not on the curve */
int btpad_p256_dh(const uint8_t priv[32], const uint8_t peer[64], uint8_t dh[32])
{
    uint8_t g[65];
    g[0] = 0x04;
    memcpy(g + 1, peer, 64);
    if (!br_ec_p256_m31.mul(g, 65, priv, 32, BR_EC_secp256r1)) return 0;
    memcpy(dh, g + 1, 32);
    return 1;
}
