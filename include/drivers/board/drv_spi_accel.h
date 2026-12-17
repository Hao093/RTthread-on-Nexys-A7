/*
 * Copyright (c) 2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __DRV_SPI_ACCEL_H__
#define __DRV_SPI_ACCEL_H__

#include <rtthread.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * simple_spi (SweRVolf) register offsets, see simple_spi_top.v.
 *
 * IMPORTANT: swervolf_core.v decodes the Wishbone address as
 *
 *     .adr_i (wb_m2s_spi_accel_adr[2] ? 3'd0 : wb_m2s_spi_accel_adr[5:3])
 *
 * i.e. adr_i = (byte_offset >> 3) when bit2 is 0, otherwise adr_i = 0.
 * So the byte offsets below are 8 bytes apart, NOT 4 bytes apart.
 */
#define SPI_ACCEL_BASE          0x80001100
#define SPI_ACCEL_REG_SPCR      0x00    /* control  */
#define SPI_ACCEL_REG_SPSR      0x08    /* status   */
#define SPI_ACCEL_REG_SPDR      0x10    /* data     */
#define SPI_ACCEL_REG_SPER      0x18    /* extended */
#define SPI_ACCEL_REG_SPSSR     0x20    /* slave select */

/* SPCR bits */
#define SPI_SPCR_SPIE           (1u << 7)   /* interrupt enable */
#define SPI_SPCR_SPE            (1u << 6)   /* system enable    */
#define SPI_SPCR_MSTR           (1u << 4)   /* master mode      */
#define SPI_SPCR_CPOL           (1u << 3)   /* clock polarity   */
#define SPI_SPCR_CPHA           (1u << 2)   /* clock phase      */

/* SPSR bits */
#define SPI_SPSR_SPIF           (1u << 7)   /* transfer complete */
#define SPI_SPSR_WCOL           (1u << 6)   /* write collision   */
#define SPI_SPSR_WFFULL         (1u << 3)
#define SPI_SPSR_WFEMPTY        (1u << 2)
#define SPI_SPSR_RFFULL         (1u << 1)
#define SPI_SPSR_RFEMPTY        (1u << 0)

/*
 * Clock divider select (espr = {SPER[1:0], SPCR[1:0]}).
 * The value is the divider applied to the 50 MHz system clock.
 */
#define SPI_CLKDIV_2            0x0
#define SPI_CLKDIV_4            0x1
#define SPI_CLKDIV_16           0x2
#define SPI_CLKDIV_32           0x3
#define SPI_CLKDIV_8            0x4
#define SPI_CLKDIV_64           0x5
#define SPI_CLKDIV_128          0x6
#define SPI_CLKDIV_256          0x7
#define SPI_CLKDIV_512          0x8
#define SPI_CLKDIV_1024         0x9
#define SPI_CLKDIV_2048         0xA
#define SPI_CLKDIV_4096         0xB

#define SPI_ACCEL_DEV_NAME      "spi_accel"

/* Register the accelerometer SPI bus as an RT-Thread device. */int rt_hw_spi_accel_init(void);

/* Enable the controller in master mode, mode 0, SPER=0. */
void spi_accel_enable(void);

/* Program the clock divider (SPI_CLKDIV_*). */
void spi_accel_set_clkdiv(rt_uint8_t clkdiv);

/* Set CPOL/CPHA (0,0 = SPI mode 0, required by the ADXL362). */
void spi_accel_set_mode(rt_uint8_t cpol, rt_uint8_t cpha);

/*
 * Byte-oriented helpers on top of rt_device_write / rt_device_read.
 * Both return the number of bytes transferred, or a negative error code.
 */
rt_ssize_t spi_accel_write(const rt_uint8_t *buf, rt_size_t len);
rt_ssize_t spi_accel_read(rt_uint8_t *buf, rt_size_t len);

/* Full-duplex transfer, returns number of bytes transferred. */
rt_ssize_t spi_accel_xfer(const rt_uint8_t *tx, rt_uint8_t *rx, rt_size_t len);

#ifdef __cplusplus
}
#endif

#endif /* __DRV_SPI_ACCEL_H__ */
