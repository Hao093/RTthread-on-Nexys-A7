/*
 * Copyright (c) 2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Simple run-length encoding (RLE) used by the encryption/compression lab.
 *
 * Encoding: a run of N identical bytes (1 <= N <= 255) becomes
 *
 *     [N][value]
 *
 * so the worst case is 2x expansion and the best case (long runs) is 128:1.
 * The format has no header; the decoder stops when it has produced dst_len
 * bytes.
 */

#ifndef __RLE_H__
#define __RLE_H__

#include <rtthread.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Maximum run length that fits in one count byte. */
#define RLE_MAX_RUN     255

/*
 * Encode src_len bytes from src into dst.
 *
 * Returns the number of bytes written to dst, or -RT_ERROR if dst is too
 * small (dst_cap must be at least 2 * src_len to guarantee success).
 */
rt_ssize_t rle_encode(const rt_uint8_t *src, rt_size_t src_len,
                      rt_uint8_t *dst, rt_size_t dst_cap);

/*
 * Decode src_len bytes from src into dst.
 *
 * Returns the number of bytes written to dst, or -RT_ERROR if dst is too
 * small or the input is truncated.
 */
rt_ssize_t rle_decode(const rt_uint8_t *src, rt_size_t src_len,
                      rt_uint8_t *dst, rt_size_t dst_cap);

#ifdef __cplusplus
}
#endif

#endif /* __RLE_H__ */
