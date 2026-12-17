/*
 * Copyright (c) 2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * 实验四 —— 诊断辅助命令。
 *
 * 出现未处理的中断或异常时，PSP 的默认处理函数
 * （pspDefaultEmptyIntHandler_isr）会读取 mcause/mepc/mtval 然后执行 ebreak，
 * 调试器就停在那里。这里提供两个命令，不挂调试器也能看发生了什么：
 *
 *   bike_diag   读取最近的 mcause / mepc / mtval / mstatus
 *   bike_irq    打印机器定时器中断的处理函数，与默认处理函数和
 *               rt_hw_timer_isr 对比
 *
 * 实际观察到的情况：
 *   mcause = 0x80000007  -> 机器定时器中断（正常的 1 ms tick）
 *   mepc   = 0x00003CCC  -> 在 msh_split 里，即 tick 发生在 shell 解析命令时
 *
 * 这个组合说明定时器中断落到了「默认处理函数」上，也就是
 * g_fptrIntMTimerIntHandler 还指向 pspDefaultEmptyIntHandler_isr，
 * 而不是 rt_hw_timer_isr。
 */
#include <rtthread.h>
#include <rthw.h>

#include "board.h"
#include "psp_api.h"

/* 分别定义在 drv_timer.c 和 psp_interrupts_eh1.c 里。 */
extern void rt_hw_timer_isr(void);
extern pspInterruptHandler_t g_fptrIntMTimerIntHandler;

/*
 * 打印最近一次 trap 的 CSR 信息。
 *
 *   mcause  bit31 = 1 表示中断，0 表示异常；低 31 位是原因编号
 *   mepc    被中断 / 出错的指令地址
 *   mtval   出错地址或指令位（中断时为 0）
 *   mstatus bit3(MIE) 全局中断使能，bit12:11(MPP) 特权级
 */
static void bike_diag_show(void)
{
    rt_uint32_t mcause = M_PSP_READ_CSR(D_PSP_MCAUSE_NUM);
    rt_uint32_t mepc   = M_PSP_READ_CSR(D_PSP_MEPC_NUM);
    rt_uint32_t mtval  = M_PSP_READ_CSR(D_PSP_MTVAL_NUM);
    rt_uint32_t mstatus = M_PSP_READ_CSR(0x300);

    rt_kprintf("mcause  = 0x%08X\n", mcause);
    rt_kprintf("mepc    = 0x%08X\n", mepc);
    rt_kprintf("mtval   = 0x%08X\n", mtval);
    rt_kprintf("mstatus = 0x%08X\n", mstatus);

    if (mcause & 0x80000000u)
    {
        rt_kprintf("  -> interrupt %d\n", (int)(mcause & 0x7FFFFFFFu));
    }
    else
    {
        rt_kprintf("  -> exception %d\n", (int)(mcause & 0x7FFFFFFFu));
    }
}
/*
 * bike_diag - msh 命令，打印 CSR 快照。
 */
int bike_diag(void)
{
    bike_diag_show();
    return 0;
}
MSH_CMD_EXPORT(bike_diag, show last mcause/mepc/mtval);

/*
 * bike_irq - msh 命令。
 *
 * 打印当前注册的机器定时器处理函数，并与默认处理函数、
 * rt_hw_timer_isr 对比。如果前两者相等，说明定时器中断会落到
 * pspDefaultEmptyIntHandler_isr 并触发 ebreak。
 */
int bike_irq(void)
{
    rt_kprintf("g_fptrIntMTimerIntHandler = %p\n",
               (void *)g_fptrIntMTimerIntHandler);
    rt_kprintf("  (default empty handler = %p)\n",
               (void *)pspDefaultEmptyIntHandler_isr);
    rt_kprintf("  (rt_hw_timer_isr        = %p)\n",
               (void *)rt_hw_timer_isr);
    return 0;
}
MSH_CMD_EXPORT(bike_irq, show machine timer interrupt handler);