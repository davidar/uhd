//
// SHA-256 (FIPS 180-4), streaming, for the net3 firmware's DFU FPGA alternate: alternate 0's name carries the first
// 4 bytes of the SHA-256 of the downloaded bitstream, the same number a host computes over the image file
// (b200_dfu.c, ../NET_NOTES.md "DFU").
//
// SPDX-License-Identifier: GPL-3.0-or-later
//
#ifndef B200_SHA256_H
#define B200_SHA256_H

#include <stdint.h>

typedef struct {
    uint32_t h[8];
    uint32_t nbytes_lo, nbytes_hi;      /* message length in bytes so far */
    uint8_t blk[64];
    uint32_t nblk;                      /* bytes held in blk */
} sha256_t;

void sha256_init(sha256_t *s);
void sha256_update(sha256_t *s, const uint8_t *p, uint32_t n);
void sha256_final(sha256_t *s, uint8_t out[32]);
/* the first 4 bytes of the digest as a big-endian word: printed as 8 hex digits it equals the first 8 hex digits of
 * the usual hex digest (`sha256sum`) */
uint32_t sha256_final32(sha256_t *s);

#endif
