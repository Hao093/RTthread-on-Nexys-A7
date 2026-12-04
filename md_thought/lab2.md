# 实验二：16 位车位状态显示

## 实验目标

用 16 个 LED 表示 16 个车位的占用状态，用七段数码管显示剩余车位数，用拨码开关 `SW0` / `SW1` 模拟车辆入库和出库，并在串口输出统计信息。

## 实现思路

先用一个 16 位位图统一记录车位状态，每一位对应一个车位，便于入库时分配空位、出库时释放车位，并统计占用数和剩余数。程序启动后创建两个线程：输入线程负责检测拨码开关并处理车辆进出，显示线程负责刷新 LED 和七段数码管。每次状态变化后由输入线程通过串口报告车位统计；共享位图的读写用短临界区保护。线程通过延时让出 CPU，依靠 RT-Thread 的定时器节拍中断完成唤醒与调度。拨码开关本身采用 GPIO 轮询检测，而非外部 GPIO 中断。

## 执行流程简述

在串口输入 `task2` 后，命令函数先复位 16 位车位位图、把 GPIO 配置为输出并初始化显示，然后创建 `park_input`（20 ms 周期）和 `park_display`（50 ms 周期）两个同优先级线程并启动。`park_input` 轮询拨码开关，用"本次电平与上次电平相与取反"检测上升沿，`SW0` 上升沿触发入库、`SW1` 上升沿触发出库；事件处理时先关中断对位图做读-改-写（入库找第一个 0 位置 1，出库找第一个 1 位清 0），开中断之后再打印结果和统计。`park_display` 则周期性读取位图快照，把位图直接写 LED、把剩余车位数转成 BCD 码写七段数码管。

两个线程都通过 `rt_thread_mdelay()` 挂起等待，不占用 CPU，延时到期由机器定时器节拍中断唤醒并触发调度；共享的 `parking_map` 用关中断保护，而 `rt_kprintf` 一律放在临界区之外，避免长时间关中断影响节拍和调度。

## 硬件资源与地址映射

| 资源 | 宏 | 地址 | 说明 |
|---|---|---|---|
| 拨码开关 | `READ_SW()` | `0x80001400` | 读高 16 位，`SW0` = bit0，`SW1` = bit1 |
| LED | `SET_LED()` | `0x80001404` | 16 位，bit0~bit15 对应 16 个车位 |
| GPIO 方向 | `GPIO_INOUT` | `0x80001408` | 写 `0xFFFF` 将 16 个 LED 引脚设为输出 |
| 七段码使能 | `SET_SegEn()` | `0x80001038` | 写 `0x00` 使能所有数码管 |
| 七段码数据 | `SET_SegDig()` | `0x8000103C` | 写 BCD 码，高 4 位十位、低 4 位个位 |

宏定义见 [`include/drivers/board/board.h`](../include/drivers/board/board.h)。`READ_SW()` 实际是 `READ_GPIO(GPIO_SWs) >> 16`，因为开关接在 GPIO 的高 16 位。

## 数据结构设计

用一个 16 位位图 `parking_map` 表示全部车位：

```
bit15 .................... bit1  bit0
车位16                    车位2  车位1
  1 = 已占用   0 = 空闲
```

- **入库**：从低位往高位找第一个 `0` 位，置 `1`（优先分配编号小的车位）
- **出库**：从低位往高位找第一个 `1` 位，清 `0`（先进先出）
- **统计**：`parking_count()` 用移位累加统计 `1` 的个数，`16 - 占用数` 即剩余
- **显示**：位图直接写 LED；剩余数先转 BCD（`(n/10)<<4 | n%10`）再写数码管

## 线程划分

| 线程名 | 入口函数 | 栈 | 优先级 | 周期 | 职责 |
|---|---|---|---|---|---|
| `park_input` | `parking_input_entry` | 2048 B | 10 | 20 ms | 轮询拨码开关，检测上升沿，更新位图并打印 |
| `park_display` | `parking_display_entry` | 2048 B | 10 | 50 ms | 读位图快照，刷新 LED 和七段数码管 |

两个线程优先级相同（`THREAD_PRIORITY` = 10），时间片相同（`THREAD_TIMESLICE` = 5），由 RT-Thread 的**同优先级时间片轮转**调度。`park_display` 周期更长，实际占用 CPU 更少。

### 为什么用 `rt_thread_mdelay` 而不是忙等

`rt_thread_mdelay()` 会把当前线程挂起并启动它的线程定时器，CPU 立刻切到其他就绪线程（包括 idle）。延时到期后由**机器定时器中断**（`rt_tick_increase`）唤醒。这样两个轮询线程几乎不占 CPU。

## 边沿检测

拨码开关是电平信号，按住不动会一直读到 `1`。如果直接判断电平，一次拨动会触发无数次入库。因此记录上一次的电平，只在**上升沿**（`0 → 1`）时处理：

```c
rt_uint16_t switches      = READ_SW() & (ENTRY_SWITCH_MASK | EXIT_SWITCH_MASK);
rt_uint16_t rising_edges  = switches & ~previous_switches;
previous_switches         = switches;
```

`rising_edges` 的 bit0 为 1 表示 `SW0` 刚被拨上（入库），bit1 为 1 表示 `SW1` 刚被拨上（出库）。所以操作时**必须先拨回再拨上**，否则不会产生新的上升沿。

## 并发保护

`parking_map` 被两个线程访问：

- `park_input` 线程：**读-改-写**（非原子操作）
- `park_display` 线程：只读快照

如果 `park_display` 在 `park_input` 改到一半时读取，会拿到不一致的位图。因此用**关中断**保护临界区：

```c
level = rt_hw_interrupt_disable();   // 保存 mstatus.MIE 并关中断
...  // 只做位图读改写
rt_hw_interrupt_enable(level);       // 恢复
```

关中断而不是用互斥量，是因为临界区只有几条指令，关中断开销最小，也不会引起优先级反转。

### 关键：`rt_kprintf` 必须在临界区之外

`rt_kprintf` 内部会调用 `rt_vsnprintf` → `rt_device_write` → UART 驱动的 `uart_putchar`，其中包含 `rt_thread_yield()`。如果此时中断是关闭的，`yield` 无法让出 CPU，只能死等 UART 发送完成，造成**长时间关中断**，节拍中断被推迟，线程延时和调度全部失准。

所以代码中先 `rt_hw_interrupt_enable(level)`，再打印：

```c
    parking_map = map;
    rt_hw_interrupt_enable(level);      // 先恢复中断

    if (changed) { rt_kprintf(...); }   // 再打印
    else         { rt_kprintf(...); }
    parking_print_status();
```

## 线程栈大小

`rt_kprintf` 的调用链较深：

```
parking_handle_event  (16 B)
  └─ rt_kprintf       (64 B)
       └─ rt_vsnprintf (48 B)
            └─ _kputs  (16 B)
                 └─ rt_device_write (32 B)
                      └─ 设备 write 回调
                           └─ uart_putchar
```

再加上格式化分支和中断嵌套，默认的 1024 B 栈余量很小。栈溢出会踩坏相邻的 `.bss` 变量（`parking_map` 和 `task2_running` 在内存中紧邻），导致线程异常退出。因此单独定义了 `TASK2_STACK_SIZE = 2048`。

## 错误处理

`task2()` 是 msh 命令入口，做了三层检查：

1. **重复启动**：`task2_running` 为真时返回 `-RT_EBUSY`，避免创建重复线程
2. **线程创建失败**：任一 `rt_thread_create` 返回 `RT_NULL` 时，删除已创建的线程、复位 `task2_running`、返回 `-RT_ERROR`
3. **满/空保护**：入库时位图全 `1` 打印"车库已满"，出库时全 `0` 打印"车库为空"，不做无效修改

## 启动流程

```
msh > task2
  ├─ 清空位图，置 task2_running = 1
  ├─ GPIO_INOUT = 0xFFFF        配置 LED 为输出
  ├─ SET_LED(0) / SET_SegDig(0x16)  初始化显示
  ├─ rt_thread_create × 2
  ├─ rt_thread_startup × 2
  └─ 打印初始状态
```

`MSH_CMD_EXPORT(task2, ...)` 把 `task2` 注册进 finsh 命令表，链接脚本用 `KEEP(*(FSymTab))` 收集这些表项，因此可以在串口直接输入命令名执行。

## 运行与验证

```powershell
pio run -t upload          # 编译并烧录
pio device monitor -b 115200
```

串口出现 `msh >` 后输入 `task2`，预期输出：

```
实验二启动：SW0入库，SW1出库；每次操作后请先拨回再拨上
车库总车位:16, 已占用:0, 剩余:16
```

### 验证步骤

| 操作 | 预期结果 |
|---|---|
| 拨上 `SW0` 一次 | 串口打印"车辆入库成功，车位1"和统计；LED0 点亮；数码管显示 `15` |
| 再拨上 `SW0` 一次 | 车位2 被占用；数码管 `14` |
| 拨上 `SW1` 一次 | 车位1 释放；数码管 `15` |
| 连续拨 `SW0` 16 次 | 全部占满，数码管 `00`；第 17 次打印"入库失败：车库已满" |
| 全部占满后拨 `SW1` 16 次 | 逐个释放；再拨打印"出库失败：车库为空" |
| 按住 `SW0` 不放 | **不应**重复入库（边沿检测生效） |
| 同时拨上 `SW0` 和 `SW1` | 先处理入库再处理出库，净变化为 0 |

## 调试记录：`rt_timer_detach` 断言失败

### 现象

运行 `task2` 后拨动开关，串口出现：

```
assertion failed at function:rt_timer_detach, line number:302
[W/kernel.service] rt_hw_backtrace_frame_unwind is not implemented
please use: addr2line -e rtthread.elf -a -f 0x75a0
```

### 定位

`rt_timer_detach` 的断言是：

```c
RT_ASSERT(rt_object_get_type(&timer->parent) == RT_Object_Class_Timer);
```

它唯一的调用来源是线程退出路径：

```
线程入口函数返回
  → ra = _thread_exit()          （线程栈初始化时写入）
      → rt_timer_detach(&thread->thread_timer)
```

说明**有线程的入口函数返回了**，`_thread_exit` 去 detach 它自己的定时器时，`thread` 指针已无效。

### 根因

两个问题叠加：

1. **`rt_kprintf` 在关中断区内执行**，导致长时间关中断，节拍中断丢失，调度时序错乱
2. **1024 B 线程栈不足**，`rt_kprintf` 调用链溢出，踩坏紧邻的 `task2_running`（`.bss` 中与 `parking_map` 相邻），使其变为 0，两个线程的 `while (task2_running)` 循环条件失效，函数返回

### 修复

1. 把 `rt_kprintf` 移到 `rt_hw_interrupt_enable()` 之后
2. 线程栈从 1024 B 增加到 2048 B（`TASK2_STACK_SIZE`）

### 与参考实现 `parking_lot.c` 的对比

`parking_lot.c` 能正常运行，是因为它恰好避开了这两个问题：

- 打印本来就在临界区外
- 只在剩余车位数变化时打印，频率低
- 线程循环是 `while (1)`，即使栈被踩也不会返回，问题被掩盖

### 后续建议

两个循环条件 `while (task2_running)` 建议改为 `while (1)` + 显式 `if (!task2_running) break;`，这样退出时会留下串口日志，便于定位，而不是直接触发断言崩溃。

## 主要代码

[`src/applications/task2.c`](../src/applications/task2.c)

实物运行照片请在开发板运行后补拍。