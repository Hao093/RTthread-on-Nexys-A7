/*
 * Copyright (c) 2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * ADXL362 3-axis accelerometer driver (Nexys A7, on-board, SPI).
 */

#ifndef __ADXL362_H__
#define __ADXL362_H__

#include <rtthread.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Register map (see ADXL362 datasheet) */
#define ADXL362_REG_DEVID_AD        0x00
#define ADXL362_REG_DEVID_MST       0x01
#define ADXL362_REG_PARTID          0x02
#define ADXL362_REG_REVID           0x03
#define ADXL362_REG_XDATA_L         0x0E
#define ADXL362_REG_XDATA_H         0x0F
#define ADXL362_REG_YDATA_L         0x10
#define ADXL362_REG_YDATA_H         0x11
#define ADXL362_REG_ZDATA_L         0x12
#define ADXL362_REG_ZDATA_H         0x13
#define ADXL362_REG_STATUS          0x0B
#define ADXL362_REG_TEMP_L          0x14
#define ADXL362_REG_TEMP_H          0x15
#define ADXL362_REG_FIFO_CTL        0x28
#define ADXL362_REG_FILTER_CTL      0x2C
#define ADXL362_REG_POWER_CTL       0x2D
#define ADXL362_REG_SOFT_RESET      0x1F

/* STATUS bits */
#define ADXL362_STATUS_ERR_USER_REGS    (1u << 7)
#define ADXL362_STATUS_AWAKE            (1u << 6)
#define ADXL362_STATUS_INACT            (1u << 5)
#define ADXL362_STATUS_ACT              (1u << 4)
#define ADXL362_STATUS_FIFO_OVERRUN     (1u << 3)
#define ADXL362_STATUS_FIFO_WATERMARK   (1u << 2)
#define ADXL362_STATUS_FIFO_READY       (1u << 1)
#define ADXL362_STATUS_DATA_READY       (1u << 0)

/* POWER_CTL */
#define ADXL362_POWER_CTL_MEASURE       (0x02)
#define ADXL362_POWER_CTL_STANDBY       (0x00)
#define ADXL362_POWER_CTL_RESET         (0x52)

/* FILTER_CTL: ODR and range */
#define ADXL362_FILTER_CTL_RANGE_2G     (0x00)
#define ADXL362_FILTER_CTL_RANGE_4G     (0x01)
#define ADXL362_FILTER_CTL_RANGE_8G     (0x02)

#define ADXL362_ODR_12_5HZ              (0)
#define ADXL362_ODR_25HZ                (1)
#define ADXL362_ODR_50HZ                (2)
#define ADXL362_ODR_100HZ               (3)
#define ADXL362_ODR_200HZ               (4)
#define ADXL362_ODR_400HZ               (5)

/* 1 LSB = 1 mg at +-2 g */
#define ADXL362_MG_PER_LSB_2G           1.0f

struct adxl362_sample
{
    rt_int16_t x;       /* raw counts */
    rt_int16_t y;
    rt_int16_t z;
    rt_tick_t  tick;    /* timestamp */
};

/* Initialise the chip: soft reset, 400 Hz, +-2 g, measurement mode. */
rt_err_t adxl362_init(void);

/* Read the three axes. Returns RT_EOK on success. */
rt_err_t adxl362_read(struct adxl362_sample *sample);

/* Convert raw counts to milli-g. */
static inline rt_int32_t adxl362_to_mg(rt_int16_t raw)
{
    return (rt_int32_t)raw * 1000 / 1024;   /* 1 LSB = 1 mg at +-2 g */
}

#ifdef __cplusplus
}
#endif

#endif /* __ADXL362_H__ */
