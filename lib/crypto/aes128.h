/*
 * Copyright (c) 2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Minimal AES-128 (ECB) implementation for the encryption/compression lab.
 *
 * Only what the lab needs: 128-bit key, 16-byte block, encrypt and decrypt.
 * No padding, no CBC/CTR, no key schedule caching beyond the expanded key.
 *
 * Reference: FIPS-197 (Advanced Encryption Standard).
 */

#ifndef __AES128_H__
#define __AES128_H__

#include <rtthread.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AES128_BLOCK_SIZE   16
#define AES128_KEY_SIZE     16

/* Expanded key: 11 round keys x 16 bytes */
struct aes128_ctx
{
    rt_uint8_t round_key[176];
};

void aes128_set_key(struct aes128_ctx *ctx, const rt_uint8_t key[AES128_KEY_SIZE]);

/* Encrypt / decrypt exactly one 16-byte block. in and out may alias. */
void aes128_encrypt_block(const struct aes128_ctx *ctx,
                          const rt_uint8_t in[AES128_BLOCK_SIZE],
                          rt_uint8_t out[AES128_BLOCK_SIZE]);
void aes128_decrypt_block(const struct aes128_ctx *ctx,
                          const rt_uint8_t in[AES128_BLOCK_SIZE],
                          rt_uint8_t out[AES128_BLOCK_SIZE]);

/*
 * ECB helpers over a whole buffer. The buffer length must be a multiple of
 * 16; callers are responsible for padding.
 */
void aes128_ecb_encrypt(const struct aes128_ctx *ctx,
                        const rt_uint8_t *in, rt_uint8_t *out, rt_size_t len);
void aes128_ecb_decrypt(const struct aes128_ctx *ctx,
                        const rt_uint8_t *in, rt_uint8_t *out, rt_size_t len);

#ifdef __cplusplus
}
#endif

#endif /* __AES128_H__ */
