/*
 * Copyright (c) 2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * 实验四 —— 共享单车状态监测 Demo，阶段 1：传感器采集任务。
 *
 * 数据流：
 *
 *     ADXL362 (SPI) -> bike_sensor 线程 (100 Hz) -> 消息队列
 *                                                     |
 *                                          （阶段 2 加入 analyzer 消费）
 *
 * 采集线程读取 ADXL362，把原始计数换算成 mg（1 LSB = 1 mg @ ±2g），
 * 然后通过消息队列把样本交给下游。队列把「采样」和「处理」解耦，
 * 下游处理变慢时不会阻塞采集循环。
 *
 * 设计说明：
 *   - 采样周期 10 ms（100 Hz）。ADXL362 配置为 400 Hz ODR，
 *     因此两次读取之间有 4 个新样本。
 *   - 队列深度 16（约 160 ms）。没有消费者时队列会满，rt_mq_send 失败，
 *     这些样本计入 bike_dropped。
 *   - 采集线程栈 3072 字节。原来用 2048 时实测已用 1728（84%），
 *     调用链 bike_sensor_entry -> adxl362_read -> adxl362_read_burst ->
 *     spi_accel_xfer -> spi_accel_xfer_byte，再加上出错路径的 rt_kprintf，
 *     余量太小；改成 3072 后使用率约 56%。
 *   - bike_start() 在 shell 线程里调用 adxl362_init()。adxl362_init 内部
 *     用忙等而不是 rt_thread_mdelay()：在 SPI 初始化中途让出调度器，
 *     偶尔会跑进 PSP 的默认中断处理函数。
 *
 * msh 命令：
 *   bike_start   初始化 ADXL362，创建消息队列和采集线程
 *   bike_stop    停止采集线程并删除消息队列
 *   bike_stats   显示计数、队列占用和栈使用
 */
#include <rtthread.h>

#include "board.h"
#include "adxl362.h"

/* 队列深度：16 个样本，100 Hz 下约 160 ms 的缓冲。 */
#define BIKE_SAMPLE_MQ_DEPTH    16
/* 采样周期：10 ms，即 100 Hz。 */
#define BIKE_SENSOR_PERIOD_MS   10

/*
 * 线程栈大小。2048 时实测已用 1728 字节（84%），余量太小；
 * 改成 3072 后给出错路径的 rt_kprintf 留出空间。
 */
#define BIKE_SENSOR_STACK       3072

/* 采集线程优先级 10：高于 analyzer/comm，低于 trace。 */
#define BIKE_SENSOR_PRIORITY    10

/* 同优先级线程时间片轮转的时间片。 */
#define BIKE_SENSOR_TIMESLICE   10

/* 一个采样点：三轴加速度（mg）和时间戳。 */
struct bike_sample
{
    rt_int16_t x;       /* 单位 mg */
    rt_int16_t y;
    rt_int16_t z;
    rt_tick_t  tick;    /* 采样时的系统 tick */
};

/* 消息队列：采集线程写入，后续由 analyzer 线程读取。 */
static rt_mq_t      bike_mq        = RT_NULL;

/* 采集线程句柄；线程退出时清零。 */
static rt_thread_t  bike_sensor_tid = RT_NULL;

/* bike_stop() 把它置为 RT_FALSE，采集循环随之退出。 */
static volatile rt_bool_t bike_running = RT_FALSE;

/* bike_stats() 显示的计数器。 */
static rt_uint32_t  bike_samples   = 0;
static rt_uint32_t  bike_dropped   = 0;

/*
 * 采集线程入口。
 *
 * 以 100 Hz 循环：读 ADXL362，换算成 mg，压入消息队列。
 * 队列满时丢弃样本并计数，保证下游卡住时采集循环不会被阻塞。
 */
static void bike_sensor_entry(void *parameter)
{
    struct adxl362_sample raw;
    struct bike_sample s;

    RT_UNUSED(parameter);

    rt_kprintf("bike_sensor: entered\n");

    while (bike_running)
    {
        if (adxl362_read(&raw) == RT_EOK)
        {
            s.x = (rt_int16_t)adxl362_to_mg(raw.x);
            s.y = (rt_int16_t)adxl362_to_mg(raw.y);
            s.z = (rt_int16_t)adxl362_to_mg(raw.z);
            s.tick = raw.tick;

            bike_samples++;

            if (rt_mq_send(bike_mq, &s, sizeof(s)) != RT_EOK)
            {
                bike_dropped++;
            }
        }
        else
        {
            rt_kprintf("bike_sensor: read failed\n");
        }

        rt_thread_mdelay(BIKE_SENSOR_PERIOD_MS);
    }

    rt_kprintf("bike_sensor: exit\n");
    bike_sensor_tid = RT_NULL;
}
/*
 * bike_start - msh 命令。
 *
 * 1. adxl362_init()   配置加速度计（内部忙等，SPI 初始化期间不让出调度器）
 * 2. rt_mq_create()   创建 16 项消息队列
 * 3. rt_thread_create 创建采集线程（优先级 10，栈 3072）
 * 4. rt_thread_startup 启动线程
 *
 * 已在运行时返回 -RT_EBUSY，初始化失败返回 -RT_ERROR。
 */
int bike_start(void)
{
    if (bike_running)
    {
        rt_kprintf("bike: already running\n");
        return -RT_EBUSY;
    }

    rt_kprintf("bike: init adxl362...\n");
    if (adxl362_init() != RT_EOK)
    {
        rt_kprintf("bike: adxl362 init failed\n");
        return -RT_ERROR;
    }
    rt_kprintf("bike: adxl362 ok\n");

    bike_mq = rt_mq_create("bike_mq", sizeof(struct bike_sample),
                           BIKE_SAMPLE_MQ_DEPTH, RT_IPC_FLAG_FIFO);
    if (bike_mq == RT_NULL)
    {
        rt_kprintf("bike: mq create failed\n");
        return -RT_ERROR;
    }
    rt_kprintf("bike: mq ok\n");

    bike_samples = 0;
    bike_dropped = 0;
    bike_running = RT_TRUE;

    bike_sensor_tid = rt_thread_create("bike_sensor", bike_sensor_entry, RT_NULL,
                                       BIKE_SENSOR_STACK, BIKE_SENSOR_PRIORITY,
                                       BIKE_SENSOR_TIMESLICE);
    if (bike_sensor_tid == RT_NULL)
    {
        bike_running = RT_FALSE;
        rt_mq_delete(bike_mq);
        bike_mq = RT_NULL;
        rt_kprintf("bike: thread create failed\n");
        return -RT_ERROR;
    }
    rt_kprintf("bike: thread created\n");

    rt_thread_startup(bike_sensor_tid);
    rt_kprintf("bike: sensor started (100 Hz)\n");

    return RT_EOK;
}MSH_CMD_EXPORT(bike_start, start bike monitor);

/*
 * bike_stop - msh 命令。
 *
 * 清 bike_running，等待采集线程退出循环（退出时把 bike_sensor_tid 置空），
 * 然后删除消息队列。
 */
int bike_stop(void)
{
    if (!bike_running)
    {
        rt_kprintf("bike: not running\n");
        return RT_EOK;
    }

    bike_running = RT_FALSE;

    /* wait for the sensor thread to leave its loop */
    while (bike_sensor_tid != RT_NULL)
    {
        rt_thread_mdelay(10);
    }

    if (bike_mq != RT_NULL)
    {
        rt_mq_delete(bike_mq);
        bike_mq = RT_NULL;
    }

    rt_kprintf("bike: stopped, samples=%d dropped=%d\n",
               (int)bike_samples, (int)bike_dropped);

    return RT_EOK;
}
MSH_CMD_EXPORT(bike_stop, stop bike monitor);

/*
 * bike_stats - msh 命令。
 *
 * 打印样本数、丢弃数、队列占用和采集线程栈使用。
 * 目前还没有消费者，队列一直是满的，dropped 会持续增长——
 * 加入 analyzer 之前这是正常现象。
 */
int bike_stats(void)
{
    rt_uint32_t queued = 0;

    if (bike_mq != RT_NULL)
    {
        queued = bike_mq->entry;
    }

    rt_kprintf("bike monitor: %s\n", bike_running ? "running" : "stopped");
    rt_kprintf("  samples: %d\n", (int)bike_samples);
    rt_kprintf("  dropped: %d\n", (int)bike_dropped);
    rt_kprintf("  mq: %d/%d\n", (int)queued, BIKE_SAMPLE_MQ_DEPTH);

    if (bike_sensor_tid != RT_NULL)
    {
        rt_kprintf("  sensor stack: %d/%d\n",
                   (int)(bike_sensor_tid->stack_size -
                         (rt_uint32_t)((rt_uint8_t *)bike_sensor_tid->stack_addr +
                                       bike_sensor_tid->stack_size -
                                       (rt_uint8_t *)bike_sensor_tid->sp)),
                   (int)bike_sensor_tid->stack_size);
    }

    return RT_EOK;
}
MSH_CMD_EXPORT(bike_stats, show bike monitor stats);
