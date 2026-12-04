/*
 * Copyright (c) 2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Simple run-length encoding (RLE).
 */

#include "rle.h"

rt_ssize_t rle_encode(const rt_uint8_t *src, rt_size_t src_len,
                      rt_uint8_t *dst, rt_size_t dst_cap)
{
    rt_size_t i = 0;
    rt_size_t out = 0;

    if (src == RT_NULL || dst == RT_NULL)
    {
        return -RT_ERROR;
    }

    while (i < src_len)
    {
        rt_uint8_t value = src[i];
        rt_size_t run = 1;

        while ((i + run < src_len) && (src[i + run] == value) && (run < RLE_MAX_RUN))
        {
            run++;
        }

        if (out + 2 > dst_cap)
        {
            return -RT_ERROR;
        }

        dst[out++] = (rt_uint8_t)run;
        dst[out++] = value;
        i += run;
    }

    return (rt_ssize_t)out;
}

rt_ssize_t rle_decode(const rt_uint8_t *src, rt_size_t src_len,
                      rt_uint8_t *dst, rt_size_t dst_cap)
{
    rt_size_t i = 0;
    rt_size_t out = 0;

    if (src == RT_NULL || dst == RT_NULL)
    {
        return -RT_ERROR;
    }

    while (i + 1 < src_len)
    {
        rt_size_t run = src[i];
        rt_uint8_t value = src[i + 1];

        i += 2;

        if (run == 0)
        {
            return -RT_ERROR;
        }
        if (out + run > dst_cap)
        {
            return -RT_ERROR;
        }

        while (run--)
        {
            dst[out++] = value;
        }
    }

    return (rt_ssize_t)out;
}
