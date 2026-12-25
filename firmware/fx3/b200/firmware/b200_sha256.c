//
// SHA-256 (FIPS 180-4 sections 4.1.2, 4.2.2, 5.1.1, 5.3.3, 6.2), streaming. See b200_sha256.h.
//
// Written for the FX3's ARM926EJ-S: a 16-word rolling message schedule, rotations as ROR operands, eight rounds per
// loop pass. ../NET_NOTES.md "DFU" gives the instruction count per block and the time per 4 KiB DFU block.
//
// SPDX-License-Identifier: GPL-3.0-or-later
//
#include "b200_sha256.h"

static const uint32_t K[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
};

#define ROR(x, n) (((x) >> (n)) | ((x) << (32 - (n))))

/* Eight rounds per loop pass with the working variables renamed instead of moved, the schedule word computed in
 * place (w[j & 15]); -O2 for this function whatever the build's level (the firmware builds -Os). */
#define S0(x) (ROR(x, 2) ^ ROR(x, 13) ^ ROR(x, 22))
#define S1(x) (ROR(x, 6) ^ ROR(x, 11) ^ ROR(x, 25))
#define s0(x) (ROR(x, 7) ^ ROR(x, 18) ^ ((x) >> 3))
#define s1(x) (ROR(x, 17) ^ ROR(x, 19) ^ ((x) >> 10))
#define WX(j) (w[(j) & 15] += s1(w[((j) + 14) & 15]) + w[((j) + 9) & 15] + s0(w[((j) + 1) & 15]))
#define RND(a, b, c, d, e, f, g, h, k, wv) do { \
        uint32_t t1_ = (h) + S1(e) + ((((f) ^ (g)) & (e)) ^ (g)) + (k) + (wv); \
        (d) += t1_; (h) = t1_ + S0(a) + ((((a) | (b)) & (c)) | ((a) & (b))); } while (0)

__attribute__((optimize("O2")))
static void compress(uint32_t h[8], const uint8_t *p)
{
    uint32_t w[16], a, b, c, d, e, f, g, hh;
    const uint32_t *k = K;
    int i;
    for (i = 0; i < 16; i++, p += 4) w[i] = (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
    a = h[0]; b = h[1]; c = h[2]; d = h[3]; e = h[4]; f = h[5]; g = h[6]; hh = h[7];
    for (i = 0; i < 16; i += 8, k += 8) {
        RND(a, b, c, d, e, f, g, hh, k[0], w[i + 0]); RND(hh, a, b, c, d, e, f, g, k[1], w[i + 1]);
        RND(g, hh, a, b, c, d, e, f, k[2], w[i + 2]); RND(f, g, hh, a, b, c, d, e, k[3], w[i + 3]);
        RND(e, f, g, hh, a, b, c, d, k[4], w[i + 4]); RND(d, e, f, g, hh, a, b, c, k[5], w[i + 5]);
        RND(c, d, e, f, g, hh, a, b, k[6], w[i + 6]); RND(b, c, d, e, f, g, hh, a, k[7], w[i + 7]);
    }
    for (; i < 64; i += 8, k += 8) {
        RND(a, b, c, d, e, f, g, hh, k[0], WX(i + 0)); RND(hh, a, b, c, d, e, f, g, k[1], WX(i + 1));
        RND(g, hh, a, b, c, d, e, f, k[2], WX(i + 2)); RND(f, g, hh, a, b, c, d, e, k[3], WX(i + 3));
        RND(e, f, g, hh, a, b, c, d, k[4], WX(i + 4)); RND(d, e, f, g, hh, a, b, c, k[5], WX(i + 5));
        RND(c, d, e, f, g, hh, a, b, k[6], WX(i + 6)); RND(b, c, d, e, f, g, hh, a, k[7], WX(i + 7));
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
}

void sha256_init(sha256_t *s)
{
    static const uint32_t iv[8] = { 0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
                                    0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u };
    int i;
    for (i = 0; i < 8; i++) s->h[i] = iv[i];
    s->nbytes_lo = s->nbytes_hi = 0; s->nblk = 0;
}

void sha256_update(sha256_t *s, const uint8_t *p, uint32_t n)
{
    uint32_t lo = s->nbytes_lo + n;
    if (lo < s->nbytes_lo) s->nbytes_hi++;
    s->nbytes_lo = lo;
    if (s->nblk) {
        while (n && s->nblk < 64) { s->blk[s->nblk++] = *p++; n--; }
        if (s->nblk < 64) return;
        compress(s->h, s->blk); s->nblk = 0;
    }
    for (; n >= 64; n -= 64, p += 64) compress(s->h, p);
    while (n--) s->blk[s->nblk++] = *p++;
}

void sha256_final(sha256_t *s, uint8_t out[32])
{
    uint32_t hi = s->nbytes_hi << 3 | s->nbytes_lo >> 29, lo = s->nbytes_lo << 3;   /* length in bits */
    int i;
    s->blk[s->nblk++] = 0x80;
    if (s->nblk > 56) { while (s->nblk < 64) s->blk[s->nblk++] = 0; compress(s->h, s->blk); s->nblk = 0; }
    while (s->nblk < 56) s->blk[s->nblk++] = 0;
    for (i = 0; i < 4; i++) { s->blk[56 + i] = (uint8_t)(hi >> (24 - 8 * i)); s->blk[60 + i] = (uint8_t)(lo >> (24 - 8 * i)); }
    compress(s->h, s->blk);
    for (i = 0; i < 32; i++) out[i] = (uint8_t)(s->h[i / 4] >> (24 - 8 * (i % 4)));
}

uint32_t sha256_final32(sha256_t *s)
{
    uint8_t d[32];
    sha256_final(s, d);
    return (uint32_t)d[0] << 24 | (uint32_t)d[1] << 16 | (uint32_t)d[2] << 8 | d[3];
}
