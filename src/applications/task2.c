#include <rtthread.h>
#include "appdef.h"

#define PARKING_CAPACITY       16
#define PARKING_POLL_MS        20
#define ENTRY_SWITCH_MASK      0x0001
#define EXIT_SWITCH_MASK       0x0002
/* rt_kprintf 调用链较深（rt_vsnprintf -> rt_device_write -> uart_putchar），1KB 栈不够 */
#define TASK2_STACK_SIZE       2048


static volatile rt_uint16_t parking_map;
static rt_thread_t input_thread;
static rt_thread_t display_thread;
static rt_bool_t task2_running;

static rt_uint32_t parking_count(rt_uint16_t map)
{
    rt_uint32_t count = 0;

    while (map != 0)
    {
        count += map & 1u;
        map >>= 1;
    }

    return count;
}

static rt_uint16_t parking_snapshot(void)
{
    rt_base_t level;
    rt_uint16_t map;

    level = rt_hw_interrupt_disable();
    map = parking_map;
    rt_hw_interrupt_enable(level);

    return map;
}

static void parking_print_status(void)
{
    rt_uint32_t occupied = parking_count(parking_snapshot());

    rt_kprintf("车库总车位:%d, 已占用:%d, 剩余:%d\n",
               PARKING_CAPACITY, occupied, PARKING_CAPACITY - occupied);
}

static void parking_handle_event(rt_bool_t entering)
{
    rt_base_t level;
    rt_uint16_t map;
    rt_int32_t spot;
    rt_bool_t changed = RT_FALSE;

    level = rt_hw_interrupt_disable();
    map = parking_map;

    if (entering)
    {
        for (spot = 0; spot < PARKING_CAPACITY; spot++)
        {
            if ((map & (1u << spot)) == 0)
            {
                map |= (rt_uint16_t)(1u << spot);
                changed = RT_TRUE;
                break;
            }
        }
    }
    else
    {
        for (spot = 0; spot < PARKING_CAPACITY; spot++)
        {
            if (map & (1u << spot))
            {
                map &= (rt_uint16_t)~(1u << spot);
                changed = RT_TRUE;
                break;
            }
        }
    }

    parking_map = map;
    rt_hw_interrupt_enable(level);

    /* 打印必须在恢复中断之后，rt_kprintf 内部会 rt_thread_yield */
    if (changed)
    {
        rt_kprintf("%s成功，车位%d\n",
                   entering ? "车辆入库" : "车辆出库", spot + 1);
    }
    else
    {
        rt_kprintf("%s：%s\n",
                   entering ? "入库失败" : "出库失败",
                   entering ? "车库已满" : "车库为空");
    }
    parking_print_status();

}

static void parking_input_entry(void *parameter)
{
    rt_uint16_t previous_switches = 0;

    RT_UNUSED(parameter);

    while (task2_running)
    {
        rt_uint16_t switches = (rt_uint16_t)(READ_SW() & (ENTRY_SWITCH_MASK | EXIT_SWITCH_MASK));
        rt_uint16_t rising_edges = switches & (rt_uint16_t)~previous_switches;

        if (rising_edges & ENTRY_SWITCH_MASK)
        {
            parking_handle_event(RT_TRUE);
        }
        if (rising_edges & EXIT_SWITCH_MASK)
        {
            parking_handle_event(RT_FALSE);
        }

        previous_switches = switches;
        rt_thread_mdelay(PARKING_POLL_MS);
    }
}

static void parking_display_entry(void *parameter)
{
    RT_UNUSED(parameter);

    while (task2_running)
    {
        rt_uint16_t map = parking_snapshot();
        rt_uint32_t remaining = PARKING_CAPACITY - parking_count(map);
        rt_uint8_t bcd = (rt_uint8_t)(((remaining / 10u) << 4) | (remaining % 10u));

        SET_LED(map);
        SET_SegEn(0x00);
        SET_SegDig(bcd);

        rt_thread_mdelay(50);
    }
}

int task2(void)
{
    if (task2_running)
    {
        rt_kprintf("实验二已经运行\n");
        return -RT_EBUSY;
    }

    parking_map = 0;
    task2_running = RT_TRUE;
    WRITE_GPIO(GPIO_INOUT, 0xFFFF);
    SET_LED(0);
    SET_SegEn(0x00);
    SET_SegDig(0x16);

    input_thread = rt_thread_create("park_input", parking_input_entry, RT_NULL,
                                    TASK2_STACK_SIZE, THREAD_PRIORITY,
                                    THREAD_TIMESLICE);
    display_thread = rt_thread_create("park_display", parking_display_entry, RT_NULL,
                                      TASK2_STACK_SIZE, THREAD_PRIORITY,
                                      THREAD_TIMESLICE);

    if ((input_thread == RT_NULL) || (display_thread == RT_NULL))
    {
        if (input_thread != RT_NULL)
        {
            rt_thread_delete(input_thread);
            input_thread = RT_NULL;
        }
        if (display_thread != RT_NULL)
        {
            rt_thread_delete(display_thread);
            display_thread = RT_NULL;
        }
        task2_running = RT_FALSE;
        rt_kprintf("实验二线程创建失败\n");
        return -RT_ERROR;
    }

    rt_thread_startup(input_thread);
    rt_thread_startup(display_thread);
    rt_kprintf("实验二启动：SW0入库，SW1出库；每次操作后请先拨回再拨上\n");
    parking_print_status();

    return RT_EOK;
}
MSH_CMD_EXPORT(task2, Run the 16-space parking lot experiment);