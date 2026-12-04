/*
 * Copyright (c) 2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SPI bus driver for the SweRVolf "simple_spi" controller that drives the
 * on-board ADXL362 accelerometer (Nexys A7, PMOD JC).
 *
 * The controller is a Motorola MC68HC11 style SPI block:
 *   SPCR  - control (enable / master / CPOL / CPHA / clock divider)
 *   SPSR  - status  (SPIF is set when a transfer completes)
 *   SPDR  - data    (write to start a transfer, read to get the received byte)
 *   SPER  - extended clock divider
 *   SPSSR - slave select (bit0 -> SS0, active low on the pin)
 *
 * Only 8-bit, full-duplex, master mode transfers are supported.
 */

#include <rtthread.h>
#include <rthw.h>
#include <string.h>

#include "board.h"
#include "drv_spi_accel.h"

#ifdef RT_USING_FINSH
#include <finsh.h>
#endif

#define SPI_TIMEOUT_TICKS       (RT_TICK_PER_SECOND / 10)   /* 100 ms per byte */

struct spi_accel_dev
{
    struct rt_device parent;
    struct rt_spinlock lock;
    rt_uint8_t clkdiv;
};

static struct spi_accel_dev spi_accel;

rt_inline void spcr_write(rt_uint8_t val)
{
    *(volatile rt_uint8_t *)(SPI_ACCEL_BASE + SPI_ACCEL_REG_SPCR) = val;
}

rt_inline rt_uint8_t spcr_read(void)
{
    return *(volatile rt_uint8_t *)(SPI_ACCEL_BASE + SPI_ACCEL_REG_SPCR);
}

rt_inline rt_uint8_t spsr_read(void)
{
    return *(volatile rt_uint8_t *)(SPI_ACCEL_BASE + SPI_ACCEL_REG_SPSR);
}

rt_inline void spdr_write(rt_uint8_t val)
{
    *(volatile rt_uint8_t *)(SPI_ACCEL_BASE + SPI_ACCEL_REG_SPDR) = val;
}

rt_inline rt_uint8_t spdr_read(void)
{
    return *(volatile rt_uint8_t *)(SPI_ACCEL_BASE + SPI_ACCEL_REG_SPDR);
}

rt_inline void sper_write(rt_uint8_t val)
{
    *(volatile rt_uint8_t *)(SPI_ACCEL_BASE + SPI_ACCEL_REG_SPER) = val;
}

rt_inline void spssr_write(rt_uint8_t val)
{
    *(volatile rt_uint8_t *)(SPI_ACCEL_BASE + SPI_ACCEL_REG_SPSSR) = val;
}

/*
 * Configure the clock divider. SPCR keeps MSTR always set by hardware, so we
 * only need to program the two low bits and the extended bits in SPER.
 */
static void spi_accel_set_clkdiv(rt_uint8_t clkdiv)
{
    rt_uint8_t spcr = spcr_read();
    rt_uint8_t sper = *(volatile rt_uint8_t *)(SPI_ACCEL_BASE + SPI_ACCEL_REG_SPER);

    /*
     * espr = {SPER[1:0], SPCR[1:0]} selects the divider. The high 6 bits of
     * SPER are the interrupt transfer count (icnt) and MUST stay 0, otherwise
     * SPIF is only asserted once every icnt+1 bytes and the driver would hang
     * waiting for it.
     */
    spcr &= (rt_uint8_t)~(SPI_SPCR_CPOL | SPI_SPCR_CPHA | 0x03);
    spcr |= (rt_uint8_t)(clkdiv & 0x03);
    spcr_write(spcr);

    sper &= (rt_uint8_t)~0x03;
    sper |= (rt_uint8_t)((clkdiv >> 2) & 0x03);
    sper_write(sper);

    spi_accel.clkdiv = clkdiv;
}
static void spi_accel_enable(void)
{
    rt_uint8_t spcr;

    /*
     * The hardware always ORs in the master bit (spcr <= dat_i | 8'h10), so
     * we only need to set SPE and keep CPOL/CPHA at 0 (mode 0, required by
     * the ADXL362). SPER must be 0 so that SPIF is asserted after every
     * single byte (tirq depends on SPER[7:6] == 0).
     */
    sper_write(0x00);

    spcr = spcr_read();
    spcr &= (rt_uint8_t)~(SPI_SPCR_SPIE | SPI_SPCR_CPOL | SPI_SPCR_CPHA);
    spcr |= SPI_SPCR_MSTR | SPI_SPCR_SPE;
    spcr_write(spcr);
}
static void spi_accel_disable(void)
{
    rt_uint8_t spcr = spcr_read();

    spcr &= (rt_uint8_t)~SPI_SPCR_SPE;
    spcr_write(spcr);
    /* SPIF is cleared by hardware when SPE goes low; also clear it here */
    spsr_read();
}

/* Assert (0) or release (1) the accelerometer chip select (SS0). */
static void spi_accel_cs(rt_bool_t assert)
{
    spssr_write(assert ? 0x00 : 0x01);
    /*
     * The ADXL362 needs CS to be stable for a few clocks before the first
     * SCLK edge. SPSSR is a plain register write with no handshake, so give
     * the slave some time to see the edge.
     */
    for (volatile int i = 0; i < 20; i++)
    {
    }
}

/*
 * Transfer one byte. Returns the received byte, or -RT_ETIMEOUT.
 * Must be called with interrupts disabled or with the driver lock held.
 */
static rt_int32_t spi_accel_xfer_byte(rt_uint8_t tx)
{
    rt_tick_t start = rt_tick_get();
    rt_uint8_t spsr;

    /*
     * simple_spi (see simple_spi_top.v) has a 4-deep write FIFO and a 4-deep
     * read FIFO. Writing SPDR enqueues one byte; the state machine pops it,
     * shifts it out on MOSI and pushes the received byte into the read FIFO.
     * Reading SPDR pops the read FIFO.
     *
     * SPIF is cleared by writing SPSR with bit7=1:
     *   spif <= (tirq | spif) & ~(wr_spsr & dat_i[7])
     * A plain read does NOT clear it.
     */
    *(volatile rt_uint8_t *)(SPI_ACCEL_BASE + SPI_ACCEL_REG_SPSR) = SPI_SPSR_SPIF;
    spdr_write(tx);

    /* wait for the byte to be shifted out and pushed into the read FIFO */
    while ((spsr_read() & SPI_SPSR_SPIF) == 0)
    {
        if (rt_tick_get() - start > SPI_TIMEOUT_TICKS)
        {
            return -RT_ETIMEOUT;
        }
    }

    spsr = spsr_read();

    /*
     * The read FIFO must not be empty, otherwise SPDR holds stale data.
     * SPIF is asserted by tirq when the shift register finishes, which is
     * one clock before rfwe pushes the byte into the read FIFO, so poll
     * RFEMPTY as well instead of failing immediately.
     */
    while (spsr & SPI_SPSR_RFEMPTY)
    {
        if (rt_tick_get() - start > SPI_TIMEOUT_TICKS)
        {
            return -RT_ETIMEOUT;
        }
        spsr = spsr_read();
    }

    return spdr_read();
}
static rt_ssize_t spi_accel_xfer_locked(const rt_uint8_t *tx, rt_uint8_t *rx,
                                        rt_size_t len)
{
    rt_size_t i;

    for (i = 0; i < len; i++)
    {
        rt_int32_t val = spi_accel_xfer_byte(tx ? tx[i] : 0xFF);

        if (val < 0)
        {
            return (rt_ssize_t)val;
        }
        if (rx)
        {
            rx[i] = (rt_uint8_t)val;
        }
    }

    return (rt_ssize_t)len;
}

static rt_err_t spi_accel_init(rt_device_t dev)
{
    /* keep CS de-asserted while idle */
    spi_accel_cs(RT_FALSE);
    spi_accel_set_clkdiv(SPI_CLKDIV_32);
    spi_accel_enable();

    return RT_EOK;
}

static rt_err_t spi_accel_open(rt_device_t dev, rt_uint16_t oflag)
{
    RT_UNUSED(oflag);
    return spi_accel_init(dev);
}

static rt_err_t spi_accel_close(rt_device_t dev)
{
    RT_UNUSED(dev);
    spi_accel_disable();
    return RT_EOK;
}

/*
 * write: send buffer, discard received bytes.
 * read : send 0xFF, store received bytes.
 */
static rt_ssize_t spi_accel_dev_write(rt_device_t dev, rt_off_t pos,
                                  const void *buffer, rt_size_t size)
{
    rt_base_t level;
    rt_ssize_t ret;

    RT_UNUSED(pos);

    if (buffer == RT_NULL || size == 0)
    {
        return 0;
    }

    level = rt_hw_interrupt_disable();
    spi_accel_cs(RT_TRUE);
    ret = spi_accel_xfer_locked((const rt_uint8_t *)buffer, RT_NULL, size);
    spi_accel_cs(RT_FALSE);
    rt_hw_interrupt_enable(level);

    return ret;
}

static rt_ssize_t spi_accel_dev_read(rt_device_t dev, rt_off_t pos,
                                 void *buffer, rt_size_t size)
{
    rt_base_t level;
    rt_ssize_t ret;

    RT_UNUSED(pos);

    if (buffer == RT_NULL || size == 0)
    {
        return 0;
    }

    level = rt_hw_interrupt_disable();
    spi_accel_cs(RT_TRUE);
    ret = spi_accel_xfer_locked(RT_NULL, (rt_uint8_t *)buffer, size);
    spi_accel_cs(RT_FALSE);
    rt_hw_interrupt_enable(level);

    return ret;
}

static rt_err_t spi_accel_control(rt_device_t dev, int cmd, void *args)
{
    switch (cmd)
    {
    case 0:     /* set clock divider, args -> rt_uint8_t* */
        if (args == RT_NULL)
        {
            return -RT_EINVAL;
        }
        spi_accel_set_clkdiv(*(rt_uint8_t *)args);
        return RT_EOK;

    case 1:     /* get clock divider, args -> rt_uint8_t* */
        if (args == RT_NULL)
        {
            return -RT_EINVAL;
        }
        *(rt_uint8_t *)args = spi_accel.clkdiv;
        return RT_EOK;

    default:
        return -RT_ENOSYS;
    }
}

static const struct rt_device_ops spi_accel_ops =
{
    .init    = spi_accel_init,
    .open    = spi_accel_open,
    .close   = spi_accel_close,
    .read    = spi_accel_dev_read,
    .write   = spi_accel_dev_write,
    .control = spi_accel_control,
};

int rt_hw_spi_accel_init(void)
{
    struct rt_device *dev = &spi_accel.parent;

    rt_spin_lock_init(&spi_accel.lock);
    spi_accel.clkdiv = SPI_CLKDIV_32;

    dev->type = RT_Device_Class_SPIBUS;
    dev->ops  = &spi_accel_ops;
    dev->user_data = &spi_accel;

    return (int)rt_device_register(dev, SPI_ACCEL_DEV_NAME,
                              RT_DEVICE_FLAG_RDWR | RT_DEVICE_FLAG_STANDALONE);
}
INIT_BOARD_EXPORT(rt_hw_spi_accel_init);

/* ------------------------------------------------------------------------- */
/* Helpers used by the ADXL362 driver                                        */
/* ------------------------------------------------------------------------- */

static struct rt_device *spi_accel_get(void)
{
    static struct rt_device *dev = RT_NULL;

    if (dev == RT_NULL)
    {
        dev = rt_device_find(SPI_ACCEL_DEV_NAME);
    }

    return dev;
}

rt_ssize_t spi_accel_write(const rt_uint8_t *buf, rt_size_t len)
{
    struct rt_device *dev = spi_accel_get();

    if (dev == RT_NULL)
    {
        return -RT_ERROR;
    }

    return rt_device_write(dev, 0, buf, len);
}

rt_ssize_t spi_accel_read(rt_uint8_t *buf, rt_size_t len)
{
    struct rt_device *dev = spi_accel_get();

    if (dev == RT_NULL)
    {
        return -RT_ERROR;
    }

    return rt_device_read(dev, 0, buf, len);
}

rt_ssize_t spi_accel_xfer(const rt_uint8_t *tx, rt_uint8_t *rx, rt_size_t len)
{
    struct rt_device *dev = spi_accel_get();
    rt_base_t level;
    rt_ssize_t ret;

    if (dev == RT_NULL)
    {
        return -RT_ERROR;
    }

    level = rt_hw_interrupt_disable();
    spi_accel_cs(RT_TRUE);
    ret = spi_accel_xfer_locked(tx, rx, len);
    spi_accel_cs(RT_FALSE);
    rt_hw_interrupt_enable(level);

    return ret;
}

/* ------------------------------------------------------------------------- */
/* msh test command                                                          */
/* ------------------------------------------------------------------------- */

#ifdef RT_USING_FINSH


static rt_uint32_t spi_accel_parse_uint(const char *str)
{
    rt_uint32_t val = 0;

    if (str == RT_NULL)
    {
        return 0;
    }

    /* accept decimal and 0x-prefixed hex */
    if (str[0] == '0' && (str[1] == 'x' || str[1] == 'X'))
    {
        str += 2;
        while (*str)
        {
            char c = *str++;

            if (c >= '0' && c <= '9')
            {
                val = val * 16 + (rt_uint32_t)(c - '0');
            }
            else if (c >= 'a' && c <= 'f')
            {
                val = val * 16 + (rt_uint32_t)(c - 'a' + 10);
            }
            else if (c >= 'A' && c <= 'F')
            {
                val = val * 16 + (rt_uint32_t)(c - 'A' + 10);
            }
            else
            {
                break;
            }
        }
    }
    else
    {
        while (*str >= '0' && *str <= '9')
        {
            val = val * 10 + (rt_uint32_t)(*str++ - '0');
        }
    }

    return val;
}
static int spi_accel_test(int argc, char **argv)
{
    rt_uint8_t tx[4];
    rt_uint8_t rx[4];
    rt_uint8_t spsr;
    rt_uint8_t spcr;
    rt_uint8_t sper;
    rt_uint8_t spssr;
    rt_uint8_t clkdiv = SPI_CLKDIV_32;
    rt_ssize_t ret;
    int i;

    if (argc >= 2)
    {
        clkdiv = (rt_uint8_t)spi_accel_parse_uint(argv[1]);
        spi_accel_set_clkdiv(clkdiv);
    }

    /* make sure the controller is enabled before touching the bus */
    spi_accel_enable();

    spcr  = spcr_read();
    sper  = *(volatile rt_uint8_t *)(SPI_ACCEL_BASE + SPI_ACCEL_REG_SPER);
    spssr = *(volatile rt_uint8_t *)(SPI_ACCEL_BASE + SPI_ACCEL_REG_SPSSR);
    spsr  = spsr_read();

    rt_kprintf("spi_accel_test: clkdiv=%d\n", clkdiv);
    rt_kprintf("  SPCR=0x%02X SPER=0x%02X SPSSR=0x%02X SPSR=0x%02X\n",
               spcr, sper, spssr, spsr);

    /*
     * Read ADXL362 PARTID (0x02). ADXL362 command byte: bit7=0 read, bit6=0
     * single byte, bit1:0 = address. So 0x02 -> command 0x02. The device
     * returns PARTID = 0xF2 on the following byte.
     */
    tx[0] = 0x02;   /* read register 0x02 (PARTID) */
    tx[1] = 0x00;   /* dummy, returns PARTID       */
    tx[2] = 0x00;
    tx[3] = 0x00;

    ret = spi_accel_xfer(tx, rx, sizeof(tx));

    rt_kprintf("  ret=%d\n", (int)ret);
    if (ret != (rt_ssize_t)sizeof(tx))
    {
        rt_kprintf("  transfer failed\n");
        return -1;
    }

    rt_kprintf("  tx:");
    for (i = 0; i < (int)sizeof(tx); i++)
    {
        rt_kprintf(" %02X", tx[i]);
    }
    rt_kprintf("\n  rx:");
    for (i = 0; i < (int)sizeof(rx); i++)
    {
        rt_kprintf(" %02X", rx[i]);
    }
    rt_kprintf("\n");

    if (rx[1] == 0xF2)
    {
        rt_kprintf("  ADXL362 PARTID = 0xF2 (OK)\n");
        return 0;
    }

    rt_kprintf("  ADXL362 PARTID = 0x%02X (unexpected, expect 0xF2)\n", rx[1]);
    return -1;
}MSH_CMD_EXPORT(spi_accel_test, test accelerometer SPI bus [clkdiv]);

#endif /* RT_USING_FINSH */
