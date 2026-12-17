/*
 * Copyright (c) 2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * ADXL362 3-axis accelerometer driver for the Nexys A7 on-board sensor.
 *
 * The chip is wired to the second simple_spi controller (0x80001100), which
 * is already wrapped by drv_spi_accel.c. This file only speaks the ADXL362
 * register protocol:
 *
 *     <CS down> <cmd 0x0B read / 0x0A write> <addr> <data...> <CS up>
 *
 * Data registers are 16-bit, little endian, two's complement, 12-bit
 * resolution left-justified in the 16-bit word (so 1 LSB = 1 mg at +-2 g).
 */

#include <rtthread.h>
#include <string.h>

#include "board.h"
#include "drv_spi_accel.h"
#include "adxl362.h"

#ifdef RT_USING_FINSH
#include <finsh.h>
#endif

#define ADXL362_CMD_READ        0x0B
#define ADXL362_CMD_WRITE       0x0A

static rt_uint8_t adxl362_read_reg(rt_uint8_t addr)
{
    rt_uint8_t tx[3] = { ADXL362_CMD_READ, addr, 0x00 };
    rt_uint8_t rx[3];

    if (spi_accel_xfer(tx, rx, 3) != 3)
    {
        return 0xFF;
    }

    return rx[2];
}

static void adxl362_write_reg(rt_uint8_t addr, rt_uint8_t val)
{
    rt_uint8_t tx[3] = { ADXL362_CMD_WRITE, addr, val };

    spi_accel_xfer(tx, RT_NULL, 3);
}

/* Read a burst of len bytes starting at addr (used for the 6 data bytes). */
static rt_err_t adxl362_read_burst(rt_uint8_t addr, rt_uint8_t *buf, rt_size_t len)
{
    rt_uint8_t tx[2 + 6];
    rt_uint8_t rx[2 + 6];
    rt_size_t i;

    if (len > 6)
    {
        return -RT_EINVAL;
    }

    tx[0] = ADXL362_CMD_READ;
    tx[1] = addr;
    for (i = 0; i < len; i++)
    {
        tx[2 + i] = 0x00;
    }

    if (spi_accel_xfer(tx, rx, len + 2) != (rt_ssize_t)(len + 2))
    {
        return -RT_EIO;
    }

    for (i = 0; i < len; i++)
    {
        buf[i] = rx[2 + i];
    }

    return RT_EOK;
}

rt_err_t adxl362_init(void)
{
    rt_uint8_t id;
    rt_uint8_t st;
    int tries;

    /* make sure the SPI controller is enabled, mode 0, 1.56 MHz */
    spi_accel_set_clkdiv(SPI_CLKDIV_32);
    spi_accel_enable();
    spi_accel_set_mode(0, 0);

    id = adxl362_read_reg(ADXL362_REG_PARTID);
    if (id != 0xF2)
    {
        rt_kprintf("adxl362: PARTID=0x%02X, expected 0xF2\n", id);
        return -RT_ERROR;
    }

    /*
     * Do NOT issue a soft reset: on this board writing 0x52 to SOFT_RESET
     * leaves the chip unresponsive (PARTID reads back 0x00). Power-on
     * defaults are fine, we only need to program the control registers.
     */

    /* FILTER_CTL (0x2C): RANGE=+-2 g (bits 7:6), ODR=400 Hz (bits 3:0) */
    adxl362_write_reg(ADXL362_REG_FILTER_CTL,
                      (rt_uint8_t)((ADXL362_FILTER_CTL_RANGE_2G << 6) |
                                   (ADXL362_ODR_400HZ << 0)));

    /* POWER_CTL (0x2D): measurement mode */
    adxl362_write_reg(ADXL362_REG_POWER_CTL, ADXL362_POWER_CTL_MEASURE);
    /*
     * Busy-wait instead of rt_thread_mdelay(): init is called from the shell
     * thread, and letting the scheduler run in the middle of SPI setup was
     * observed to occasionally end up in the default interrupt handler.
     * 20 ms at 50 MHz is roughly 1e6 loop iterations.
     */
    for (volatile int i = 0; i < 1000000; i++)
    {
    }

    /* verify the write actually landed */
    st = adxl362_read_reg(ADXL362_REG_POWER_CTL);
    if (st != ADXL362_POWER_CTL_MEASURE)
    {
        rt_kprintf("adxl362: POWER_CTL=0x%02X, write failed\n", st);
        return -RT_ERROR;
    }

    /* wait for the first sample (busy-wait, see above) */
    for (tries = 0; tries < 100; tries++)
    {
        st = adxl362_read_reg(ADXL362_REG_STATUS);
        if (st & ADXL362_STATUS_DATA_READY)
        {
            return RT_EOK;
        }
        for (volatile int i = 0; i < 100000; i++)
        {
        }
    }

    rt_kprintf("adxl362: DATA_READY never set, STATUS=0x%02X\n",
               adxl362_read_reg(ADXL362_REG_STATUS));
    return -RT_ETIMEOUT;
}
rt_err_t adxl362_read(struct adxl362_sample *sample)
{
    rt_uint8_t raw[6];
    rt_err_t err;

    if (sample == RT_NULL)
    {
        return -RT_EINVAL;
    }

    err = adxl362_read_burst(ADXL362_REG_XDATA_L, raw, sizeof(raw));
    if (err != RT_EOK)
    {
        return err;
    }

    sample->x = (rt_int16_t)((raw[1] << 8) | raw[0]);
    sample->y = (rt_int16_t)((raw[3] << 8) | raw[2]);
    sample->z = (rt_int16_t)((raw[5] << 8) | raw[4]);
    sample->tick = rt_tick_get();

    return RT_EOK;
}

/* ------------------------------------------------------------------------- */
/* msh commands                                                              */
/* ------------------------------------------------------------------------- */

#ifdef RT_USING_FINSH

int adxl362_test(void)
{
    /* keep the sample off the shell stack: it is called from finsh */
    static struct adxl362_sample s;
    rt_uint8_t id;
    rt_uint8_t st;
    int i;

    /* bring the controller to a known state before touching the chip */
    spi_accel_set_clkdiv(SPI_CLKDIV_32);
    spi_accel_enable();
    spi_accel_set_mode(0, 0);

    id = adxl362_read_reg(ADXL362_REG_PARTID);
    rt_kprintf("adxl362: PARTID=0x%02X\n", id);
    if (id != 0xF2)
    {
        rt_kprintf("adxl362: chip not responding\n");
        return -1;
    }

    if (adxl362_init() != RT_EOK)
    {
        rt_kprintf("adxl362: init failed\n");
        return -1;
    }

    st = adxl362_read_reg(ADXL362_REG_STATUS);
    rt_kprintf("adxl362: STATUS=0x%02X POWER_CTL=0x%02X\n",
               st, adxl362_read_reg(ADXL362_REG_POWER_CTL));

    rt_kprintf("adxl362: reading 10 samples at 100 ms\n");

    for (i = 0; i < 10; i++)
    {
        if (adxl362_read(&s) == RT_EOK)
        {
            rt_kprintf("  x=%6d y=%6d z=%6d\n",
                       (int)s.x, (int)s.y, (int)s.z);
        }
        else
        {
            rt_kprintf("  read failed\n");
        }
        rt_thread_mdelay(100);
    }

    rt_kprintf("adxl362: done\n");

    return 0;
}MSH_CMD_EXPORT(adxl362_test, read 10 samples from the ADXL362);

int adxl362_status(void)
{
    rt_uint8_t st = adxl362_read_reg(ADXL362_REG_STATUS);

    rt_kprintf("adxl362 status: 0x%02X  DRDY=%d AWAKE=%d ERR=%d\n",
               st,
               (st & ADXL362_STATUS_DATA_READY) ? 1 : 0,
               (st & ADXL362_STATUS_AWAKE) ? 1 : 0,
               (st & ADXL362_STATUS_ERR_USER_REGS) ? 1 : 0);

    return 0;
}
MSH_CMD_EXPORT(adxl362_status, show ADXL362 status register);
/*
 * Register dump: read every register from 0x00 to 0x2F and print it.
 *
 * The ADXL362 datasheet table is easy to misread (STATUS and YDATA_H share
 * the same address in some revisions of the document), so the fastest way to
 * pin down the real layout is to look at the actual values: with the board
 * lying flat the Z axis reads about 1000 mg, i.e. 0x03E8, so the two bytes
 * that form 0x03E8 identify ZDATA_L / ZDATA_H.
 */
int adxl362_dump(void)
{
    rt_uint8_t addr;
    rt_uint8_t id;

    /* bring the controller to a known state, but do NOT reset the chip */
    spi_accel_set_clkdiv(SPI_CLKDIV_32);
    spi_accel_enable();
    spi_accel_set_mode(0, 0);

    id = adxl362_read_reg(ADXL362_REG_PARTID);
    rt_kprintf("adxl362: PARTID=0x%02X\n", id);
    if (id != 0xF2)
    {
        rt_kprintf("adxl362: chip not responding, aborting\n");
        return -1;
    }

    rt_kprintf("adxl362 register dump (chip flat, Z should be ~0x03E8):\n");

    for (addr = 0x00; addr <= 0x2F; addr++)
    {
        rt_uint8_t val = adxl362_read_reg(addr);

        if ((addr % 8) == 0)
        {
            rt_kprintf("\n  0x%02X:", addr);
        }
        rt_kprintf(" %02X", val);
    }
    rt_kprintf("\n\n");

    rt_kprintf("  [0x08..0x0D] as X/Y/Z: ");
    rt_kprintf("%02X%02X %02X%02X %02X%02X\n",
               adxl362_read_reg(0x09), adxl362_read_reg(0x08),
               adxl362_read_reg(0x0B), adxl362_read_reg(0x0A),
               adxl362_read_reg(0x0D), adxl362_read_reg(0x0C));

    rt_kprintf("  [0x0E..0x13] as X/Y/Z: ");
    rt_kprintf("%02X%02X %02X%02X %02X%02X\n",
               adxl362_read_reg(0x0F), adxl362_read_reg(0x0E),
               adxl362_read_reg(0x11), adxl362_read_reg(0x10),
               adxl362_read_reg(0x13), adxl362_read_reg(0x12));

    return 0;
}MSH_CMD_EXPORT(adxl362_dump, dump all ADXL362 registers);
/*
 * Write test: read FILTER_CTL, write a different value, read it back.
 *
 * If the readback does not change, the SPI write path is broken (wrong
 * command byte, CS timing, or the chip rejects writes because STATUS reports
 * ERR_USER_REGS). This isolates the write path from the data path.
 */
int adxl362_wtest(void)
{
    rt_uint8_t before, after;

    spi_accel_set_clkdiv(SPI_CLKDIV_32);
    spi_accel_enable();
    spi_accel_set_mode(0, 0);

    rt_kprintf("adxl362: PARTID=0x%02X STATUS=0x%02X\n",
               adxl362_read_reg(ADXL362_REG_PARTID),
               adxl362_read_reg(ADXL362_REG_STATUS));

    before = adxl362_read_reg(ADXL362_REG_FILTER_CTL);
    rt_kprintf("adxl362: FILTER_CTL before = 0x%02X\n", before);

    /* ODR = 100 Hz, +-2 g */
    adxl362_write_reg(ADXL362_REG_FILTER_CTL, 0x03);
    rt_thread_mdelay(5);

    after = adxl362_read_reg(ADXL362_REG_FILTER_CTL);
    rt_kprintf("adxl362: FILTER_CTL after  = 0x%02X\n", after);

    if (after == 0x03)
    {
        rt_kprintf("adxl362: write path OK\n");
        return 0;
    }

    rt_kprintf("adxl362: write path BROKEN (value did not stick)\n");
    return -1;
}
MSH_CMD_EXPORT(adxl362_wtest, test ADXL362 register write path);

#endif /* RT_USING_FINSH */
