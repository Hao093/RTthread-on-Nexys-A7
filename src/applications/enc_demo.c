/*
 * Copyright (c) 2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Lab 3: encryption / compression demo driven by the on-board switches.
 *
 * Data path:
 *
 *     SW0..SW15 --> sample buffer --> [ RLE compress ] --> [ AES-128 encrypt ]
 *                        |                    |                    |
 *                        +------ LED ---------+----- 7-seg ---------+
 *
 * The switch value is expanded into a 64-byte buffer so that RLE has
 * something to compress, and the three representations are printed on the
 * console:
 *
 *     plain   : 64 bytes, hex
 *     packed  : N bytes, hex, ratio
 *     cipher  : M bytes, hex (M = ceil(N / 16) * 16)
 *
 * Commands:
 *
 *     enc_demo          start / stop the periodic demo (1 Hz)
 *     enc_once          run one round and print the result
 *     enc_test          run the built-in self test (AES FIPS-197 vector)
 */

#include <rtthread.h>
#include <string.h>

#include "board.h"
#include "appdef.h"
#include "aes128.h"
#include "rle.h"

#define ENC_DEMO_SAMPLE_LEN     64
#define ENC_DEMO_POLL_MS        50
#define ENC_DEMO_STACK_SIZE     2048
#define ENC_DEMO_PRIORITY       12

#define ENC_MAX_PACKED          (ENC_DEMO_SAMPLE_LEN * 2)
#define ENC_MAX_CIPHER          (ENC_MAX_PACKED + AES128_BLOCK_SIZE)

/* Demo key. Fixed on purpose: this is a lab, not a product. */
static const rt_uint8_t enc_demo_key[AES128_KEY_SIZE] =
{
    0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6,
    0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c
};

static struct aes128_ctx enc_ctx;
static rt_thread_t enc_demo_thread = RT_NULL;
static volatile rt_bool_t enc_demo_running = RT_FALSE;

static rt_uint8_t enc_plain[ENC_DEMO_SAMPLE_LEN];
static rt_uint8_t enc_packed[ENC_MAX_PACKED];
static rt_uint8_t enc_cipher[ENC_MAX_CIPHER];
static rt_uint8_t enc_roundtrip[ENC_MAX_PACKED];
static rt_uint8_t enc_decoded[ENC_MAX_PACKED];

static void enc_hex_dump(const char *tag, const rt_uint8_t *buf, rt_size_t len)
{
    rt_size_t i;

    rt_kprintf("%s (%d):", tag, (int)len);
    for (i = 0; i < len; i++)
    {
        if ((i % 16) == 0)
        {
            rt_kprintf("\n  ");
        }
        rt_kprintf("%02X ", buf[i]);
    }
    rt_kprintf("\n");
}

/*
 * Build a 64-byte sample from the 16 switches: each switch bit is repeated
 * four times, so a steady switch pattern produces long runs for RLE.
 */
static void enc_build_sample(rt_uint8_t *buf, rt_size_t len)
{
    rt_uint16_t sw = (rt_uint16_t)READ_SW();
    rt_size_t i;

    for (i = 0; i < len; i++)
    {
        rt_size_t bit = i / 4;

        if (bit >= 16)
        {
            bit %= 16;
        }
        buf[i] = (sw & (1u << bit)) ? 0xFF : 0x00;
    }
}

static rt_size_t enc_pad_to_block(rt_uint8_t *buf, rt_size_t len)
{
    rt_size_t padded = (len + AES128_BLOCK_SIZE - 1) / AES128_BLOCK_SIZE * AES128_BLOCK_SIZE;

    while (len < padded)
    {
        buf[len++] = 0x00;
    }

    return padded;
}

/* Run one full round. Returns 0 on success. */
static int enc_run_once(rt_bool_t verbose)
{
    rt_ssize_t packed_len;
    rt_ssize_t plain_len;
    rt_size_t cipher_len;
    rt_ssize_t restored_len;
    rt_uint16_t sw;
    int ret = 0;

    sw = (rt_uint16_t)READ_SW();
    enc_build_sample(enc_plain, sizeof(enc_plain));

    packed_len = rle_encode(enc_plain, sizeof(enc_plain),
                            enc_packed, sizeof(enc_packed));
    if (packed_len < 0)
    {
        rt_kprintf("rle_encode failed\n");
        return -1;
    }

    memcpy(enc_cipher, enc_packed, (rt_size_t)packed_len);
    cipher_len = enc_pad_to_block(enc_cipher, (rt_size_t)packed_len);

    aes128_ecb_encrypt(&enc_ctx, enc_cipher, enc_cipher, cipher_len);
    aes128_ecb_decrypt(&enc_ctx, enc_cipher, enc_roundtrip, cipher_len);

    /*
     * Decode only packed_len bytes: the zero padding that was added to reach
     * a 16-byte multiple is not RLE data and would be parsed as bogus runs.
     * enc_decoded is a separate buffer because rle_decode must not read and
     * write the same memory.
     */
    restored_len = rle_decode(enc_roundtrip, (rt_size_t)packed_len,
                              enc_decoded, sizeof(enc_decoded));
    if ((restored_len != (rt_ssize_t)sizeof(enc_plain)) ||
        (memcmp(enc_decoded, enc_plain, sizeof(enc_plain)) != 0))
    {
        rt_kprintf("round trip mismatch!\n");
        ret = -1;
    }
    plain_len = (rt_ssize_t)sizeof(enc_plain);

    /* 7-seg shows the compressed size, LED shows the switch pattern */
    SET_LED(sw);
    SET_SegEn(0x00);
    SET_SegDig((rt_uint8_t)(((packed_len / 10) << 4) | (packed_len % 10)));

    if (verbose)
    {
        rt_kprintf("--- enc round: SW=0x%04X ---\n", sw);
        enc_hex_dump("plain ", enc_plain, (rt_size_t)plain_len);
        enc_hex_dump("packed", enc_packed, (rt_size_t)packed_len);
        enc_hex_dump("cipher", enc_cipher, cipher_len);
        /*
         * Avoid '%%' here: the RT-Thread klibc formatter truncates the line
         * after a literal percent sign, so the unit is printed separately.
         */
        /*
         * Print the ratio on a single line. The RT-Thread formatter drops
         * trailing output when a format string ends with a literal '%', so
         * the unit is spelled out instead.
         */
        rt_kprintf("ratio: %d -> %d, saved %d.%d percent\n",
                   (int)plain_len, (int)packed_len,
                   (int)((plain_len - packed_len) * 100 / plain_len),
                   (int)((plain_len - packed_len) * 1000 / plain_len % 10));
        rt_kprintf("round trip: %s\n", ret == 0 ? "OK" : "FAILED");
    }

    return ret;
}

static void enc_demo_entry(void *parameter)
{
    rt_uint16_t last_sw = 0xFFFF;
    rt_bool_t first = RT_TRUE;

    RT_UNUSED(parameter);

    while (enc_demo_running)
    {
        rt_uint16_t sw = (rt_uint16_t)READ_SW();

        /*
         * Only run when the switch pattern changes, otherwise the console
         * would be flooded every second with identical data. The first round
         * always runs so the user sees the current state.
         */
        if (first || (sw != last_sw))
        {
            first = RT_FALSE;
            last_sw = sw;
            enc_run_once(RT_TRUE);
        }

        rt_thread_mdelay(ENC_DEMO_POLL_MS);
    }

    enc_demo_thread = RT_NULL;
}
int enc_demo(void)
{
    if (enc_demo_running)
    {
        enc_demo_running = RT_FALSE;
        rt_kprintf("enc_demo: stopping\n");
        return RT_EOK;
    }

    aes128_set_key(&enc_ctx, enc_demo_key);

    enc_demo_running = RT_TRUE;
    enc_demo_thread = rt_thread_create("enc_demo", enc_demo_entry, RT_NULL,
                                       ENC_DEMO_STACK_SIZE, ENC_DEMO_PRIORITY, 10);
    if (enc_demo_thread == RT_NULL)
    {
        enc_demo_running = RT_FALSE;
        rt_kprintf("enc_demo: thread create failed\n");
        return -RT_ERROR;
    }

    rt_thread_startup(enc_demo_thread);
    rt_kprintf("enc_demo: started, toggle SW0..SW15 to trigger a round\n");
    rt_kprintf("enc_demo: run 'enc_demo' again to stop\n");

    return RT_EOK;
}
MSH_CMD_EXPORT(enc_demo, start/stop encryption demo);

int enc_once(void)
{
    aes128_set_key(&enc_ctx, enc_demo_key);
    return enc_run_once(RT_TRUE);
}
MSH_CMD_EXPORT(enc_once, run one encryption round);

/*
 * FIPS-197 Appendix C.1 test vector:
 *   key       2b7e151628aed2a6abf7158809cf4f3c
 *   plaintext 3243f6a8885a308d313198a2e0370734
 *   cipher    3925841d02dc09fbdc118597196a0b32
 */
int enc_test(void)
{
    static const rt_uint8_t key[AES128_KEY_SIZE] =
    {
        0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6,
        0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c
    };
    static const rt_uint8_t plain[AES128_BLOCK_SIZE] =
    {
        0x32, 0x43, 0xf6, 0xa8, 0x88, 0x5a, 0x30, 0x8d,
        0x31, 0x31, 0x98, 0xa2, 0xe0, 0x37, 0x07, 0x34
    };
    static const rt_uint8_t expect[AES128_BLOCK_SIZE] =
    {
        0x39, 0x25, 0x84, 0x1d, 0x02, 0xdc, 0x09, 0xfb,
        0xdc, 0x11, 0x85, 0x97, 0x19, 0x6a, 0x0b, 0x32
    };
    struct aes128_ctx ctx;
    rt_uint8_t cipher[AES128_BLOCK_SIZE];
    rt_uint8_t back[AES128_BLOCK_SIZE];
    int ok;

    aes128_set_key(&ctx, key);
    aes128_encrypt_block(&ctx, plain, cipher);
    aes128_decrypt_block(&ctx, cipher, back);

    enc_hex_dump("aes plain ", plain, sizeof(plain));
    enc_hex_dump("aes cipher", cipher, sizeof(cipher));
    enc_hex_dump("aes expect", expect, sizeof(expect));

    ok = (memcmp(cipher, expect, sizeof(expect)) == 0) &&
         (memcmp(back, plain, sizeof(plain)) == 0);

    rt_kprintf("aes128: %s\n", ok ? "PASS" : "FAIL");

    return ok ? 0 : -1;
}
MSH_CMD_EXPORT(enc_test, run AES-128 FIPS-197 self test);
