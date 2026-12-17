## **一、项目总体定位：做什么？**

项目暂定名称为：

**《基于 RVFPGA 与 RT-Thread 的共享单车智能状态监测与实时性保障系统》**

本项目以共享单车为应用背景，设计一个桌面式智能监测 Demo。将 RVFPGA 开发板模拟为安装在共享单车上的智能监测终端，利用板载 ADXL362 三轴加速度传感器采集运动数据，通过 RT-Thread 实时操作系统完成数据采集、运动状态识别、异常检测和数据通信，再通过 UART 将数据传输到 PC 上位机，由上位机模拟共享单车运营管理平台，实现车辆状态可视化、振动监测和异常事件记录。

由于实验时间只有约一周，且硬件扩展条件有限，第一版不增加 GPS、无线通信模块等硬件。车辆行动路线采用预设或模拟数据展示，不将真实 GPS 定位作为项目的必要功能。

## **二、应用层：实现哪些功能？**

应用层主要围绕共享单车的状态监测展开。利用 ADXL362 采集三轴加速度数据，计算合加速度、动态加速度、RMS、峰值等特征，结合阈值和持续时间判断车辆状态。计划实现静止监测、运动状态识别、骑行振动分析、异常冲击检测和疑似倾倒检测等功能。

演示时通过人为改变开发板的放置姿态、轻微晃动开发板以及敲击桌面等方式，模拟共享单车停放、移动、路面颠簸和受到外部冲击等场景。

PC 上位机采用 Python 开发，计划使用 PySide6 构建界面，利用 PyQtGraph 绘制实时加速度曲线，通过 PySerial 实现串口通信，并使用 SQLite 保存历史数据和异常事件。上位机主要展示车辆状态、实时振动数据、异常报警、历史记录以及模拟行动路线。

## **三、系统层：需要修改和开发哪些内容？**

系统层主要是对现有 RT-Thread 应用和驱动进行扩展，不需要重新移植操作系统。

首先，完善 ADXL362 数据采集程序，建立独立的传感器采集任务，并将采集数据传递给数据分析任务。其次，开发运动状态识别和异常检测模块，负责计算加速度特征、判断车辆状态并生成异常事件。然后，设计 UART 通信协议，建立专门的通信任务，将传感器数据、车辆状态和异常事件发送给 PC 上位机，同时保留现有 FinSH/MSH 命令行调试能力。

线程之间通过 RT-Thread 已有的消息队列、信号量、互斥量和事件集等机制进行通信，避免传感器采集、数据分析和串口发送相互阻塞。

## **四、内核层：重点修改哪些内容？**

这是本项目的重要特色。除了实现应用功能，还计划对现有 RT-Thread 内核进行一定程度的深入修改，以研究和改善多任务环境下的实时性。

### 4.1 先确认现状（重要）

查过仓库里的 RT-Thread 5.1.0 源码后，有三点需要先说明：

| 想做的 | 现状 | 结论 |
|---|---|---|
| 优先级继承 | **`ipc.c` 里已经实现了**（`_thread_update_priority`、`_mutex_update_priority`、`_thread_get_mutex_priority`） | 不能算「实现」，要改成「验证 + 对比实验」或做「优先级天花板协议」 |
| 调度跟踪 | `rt_scheduler_sethook` / `rt_scheduler_switch_hook` 现成 | 可以直接用钩子，也可以改内核加更细的埋点 |
| `mcycle` 统计 | `psp_csrs.h` 里有 `D_PSP_MCYCLE_NUM = 0xB00` | 可以直接读寄存器 |

**优先级继承已经存在**，所以内核改动要换个角度：不是「从无到有实现」，而是「做对照实验证明它有效」或者「实现更强的协议」。

### 4.2 方向一：优先级继承的对照实验（推荐）

**目标**：用实验证明 RT-Thread 的优先级继承确实解决了优先级反转。

**做法**：

```
1. 构造场景：低优先级线程 L 持有互斥量，高优先级线程 H 等待，
   中优先级线程 M 持续运行（不碰互斥量）
2. 配置 A：默认（优先级继承开启）
   - H 等锁时，L 被提升到 H 的优先级
   - M 无法抢占 L，L 尽快释放锁
   - 记录 H 的等待时间
3. 配置 B：关闭优先级继承（改 ipc.c，注释掉 _thread_update_priority 调用）
   - H 等锁时，L 保持低优先级
   - M 抢占 L，L 迟迟不释放锁
   - 记录 H 的等待时间
4. 对比 A 和 B 的 H 等待时间
```

**内核改动**（很小）：

```c
/* src/rt-thread/ipc.c，_rt_mutex_take 里 */
#ifdef RT_USING_PRIORITY_INHERIT
    if (priority < mutex->priority) {
        mutex->priority = priority;
        if (mutex->priority < rt_sched_thread_get_curr_prio(mutex->owner)) {
            _thread_update_priority(mutex->owner, priority, RT_UNINTERRUPTIBLE);
        }
    }
#endif
```

**新增一个 `rtconfig.h` 开关** `RT_USING_PRIORITY_INHERIT`，默认打开，实验时关掉对比。

**工作量**：约 200 行（测试代码 + 1 处条件编译）

**产出**：对比图（H 等待时间 vs 是否开启继承）

### 4.3 方向二：优先级天花板协议（真正的内核改动）

RT-Thread 有 `rt_mutex_setprioceiling`，但只实现了「优先级天花板」的**简单版本**：

```c
/* ipc.c:865 */
mutex_prio = mutex_prio < mutex->ceiling_priority ? mutex_prio : mutex->ceiling_priority;
```

**完整的优先级天花板协议（PCP）需要**：

1. **系统天花板**：所有互斥量中最高优先级
2. **阻塞规则**：如果线程的优先级低于系统天花板，不能获取锁
3. **优先级提升**：持有锁时提升到天花板

**可以扩展实现**：

```c
/* 新增：系统天花板 */
static rt_uint8_t _system_ceiling = 0xFF;

/* 在 rt_mutex_take 里加阻塞规则 */
if (rt_sched_thread_get_curr_prio(thread) > _system_ceiling) {
    /* 优先级低于系统天花板，阻塞 */
    return -RT_EBUSY;
}
```

**工作量**：约 300 行

**亮点**：真正的内核改动，有学术价值

### 4.4 方向三：调度跟踪（钩子 + 内核埋点）

**RT-Thread 已有钩子**：

```c
void rt_scheduler_sethook(void (*hook)(rt_thread_t from, rt_thread_t to));
void rt_scheduler_switch_sethook(void (*hook)(struct rt_thread *tid));
```

**可以直接用**：

```c
static void sched_hook(rt_thread_t from, rt_thread_t to)
{
    /* 记录到环形缓冲区 */
    trace_record(from, to, rt_tick_get(), read_mcycle());
}

rt_scheduler_sethook(sched_hook);
```

**但钩子有局限**：

- 在**中断上下文**调用，不能 `rt_kprintf`
- 只记录「切换前后」，不记录「切换原因」

**如果要做更细的跟踪**，需要**改内核加埋点**：

```c
/* scheduler_up.c，在切换处加 */
RT_OBJECT_HOOK_CALL(rt_scheduler_hook, (from_thread, to_thread));
/* 新增：记录切换原因 */
trace_switch(from_thread, to_thread, RT_TRACE_REASON_TICK);
```

**埋点位置**：

| 位置 | 记录什么 |
|---|---|
| `rt_schedule()` 入口 | 调度原因（tick / yield / IPC） |
| `rt_sched_insert_thread` | 线程进入就绪队列 |
| `rt_sched_remove_thread` | 线程离开就绪队列 |
| `rt_sched_thread_change_priority` | 优先级变化 |

**工作量**：约 150 行（钩子）+ 100 行（内核埋点）

### 4.5 方向四：`mcycle` 运行时间统计

**读 `mcycle`**：

```c
static inline rt_uint64_t read_mcycle(void)
{
    rt_uint32_t lo, hi;
    __asm__ volatile ("csrr %0, mcycleh" : "=r"(hi));
    __asm__ volatile ("csrr %0, mcycle"  : "=r"(lo));
    return ((rt_uint64_t)hi << 32) | lo;
}
```

**注意**：`mcycle` 是 64 位，读的时候要**防撕裂**（先读高再读低，或者用 `csrr` 原子读）。

**在调度钩子里统计**：

```c
static rt_uint64_t last_switch_cycle;
static rt_uint64_t thread_exec_cycles[MAX_THREADS];

static void sched_hook(rt_thread_t from, rt_thread_t to)
{
    rt_uint64_t now = read_mcycle();
    /* 记录 from 线程的执行时间 */
    thread_exec_cycles[from->id] += now - last_switch_cycle;
    last_switch_cycle = now;
}
```

**统计指标**：

| 指标 | 计算方式 |
|---|---|
| 线程执行时间 | 两次切换之间的 `mcycle` 差值 |
| 最大执行时间 | 取历史最大值 |
| 平均执行时间 | 总和 / 次数 |
| 采集周期偏差 | 实际采样间隔 - 期望间隔 |
| 调度延迟 | 线程就绪到实际运行的时间差 |

**工作量**：约 100 行

### 4.6 内核改动汇总

| 方向 | 改动文件 | 改动量 | 是否必须 |
|---|---|---|---|
| 优先级继承对比实验 | `ipc.c`（加条件编译） | ~20 行 | ✅ 必须 |
| 优先级天花板协议 | `ipc.c` | ~300 行 | 可选（时间够就做） |
| 调度跟踪（钩子） | 新增 `trace.c` | ~150 行 | ✅ 必须 |
| 调度跟踪（内核埋点） | `scheduler_up.c`、`thread.c` | ~100 行 | 可选 |
| `mcycle` 统计 | 新增 `perf.c` | ~100 行 | ✅ 必须 |
| 环形缓冲区 | 新增 `ringbuffer.c` | ~80 行 | ✅ 必须 |

**总计**：必须部分约 **350 行**，可选部分约 **400 行**。

### 4.7 关于「优先级继承」的修正

原来的计划是「实现优先级继承机制」，但 **RT-Thread 已经有实现**。建议改成：

- **方案 A（推荐）**：做「优先级继承对比实验」，用条件编译开关控制继承是否生效，对比等待时间
- **方案 B**：实现「优先级天花板协议」，比优先级继承更强，是真正的内核改动
- **方案 C**：找现有优先级继承的 bug 并修复

**推荐方案 A**，因为：

1. **改动小**（20 行条件编译）
2. **能出数据**（对比图）
3. **能讲清楚原理**（优先级反转 + 继承）

### 4.8 关于「调度跟踪」的注意点

**钩子在中断上下文调用**，不能调用任何可能阻塞的函数：

```c
static void sched_hook(rt_thread_t from, rt_thread_t to)
{
    /* 这里在中断上下文！不能 rt_kprintf！ */
    /* 只能写内存（环形缓冲区） */
}
```

**环形缓冲区要无锁**（单生产者单消费者），用 `rt_atomic` 或内存屏障。

### 4.9 关于「mcycle」的注意点

**`mcycle` 是 64 位计数器**，读的时候要防撕裂：

```c
do {
    hi = read_csr(mcycleh);
    lo = read_csr(mcycle);
} while (hi != read_csr(mcycleh));
```

**另外**：`mcycle` 在 50 MHz 下约 585 年才溢出，不用担心。


## **五、实验验证：最终要证明什么？**

项目不仅要展示传感器数据和上位机界面，还要通过实验验证系统设计的有效性。

- **状态识别实验：** 通过静置、倾斜、晃动和敲击等操作，观察系统能否识别不同状态。
- **优先级反转实验：** 构造高、中、低优先级线程之间的资源竞争场景，通过 RT_USING_PRIORITY_INHERIT 开关对比优先级继承启用前后的任务等待时间。
- **调度性能实验：** 对比调度跟踪开启和关闭时的系统开销，观察线程切换次数及任务执行时间变化。
- **采集实时性实验：** 在不同线程负载和优先级配置下，测量传感器采样周期偏差、最大响应延迟和数据丢失情况。

最终通过 PC 上位机展示应用运行状态和内核性能数据，形成一个兼顾实际应用、嵌入式系统设计和操作系统内核研究的完整 Demo。

## **六、项目最终结构**

**PC 上位机：共享单车运营监测平台**

PySide6 · PyQtGraph · PySerial · SQLite

实时曲线 · 状态展示 · 异常报警 · 历史记录 · 内核监控

UART 通信协议

**RT-Thread 系统与内核增强**

应用任务 · 驱动 · IPC · 内核修改

数据采集 · 状态识别 · 异常检测 · 优先级继承对比 · 调度跟踪 · 运行时间统计

SPI 数据采集

**RVFPGA 硬件平台**

Nexys A7 · SweRV EH1 · ADXL362

三轴加速度采集 · LED · 开关 · 七段数码管

**一句话概括：** 我们要做的不只是一个读取加速度传感器的程序，而是一个以共享单车状态监测为应用场景、以 RT-Thread 为软件平台、以实时性和内核机制改进为技术重点的嵌入式系统 Demo。

以上就是目前确定的项目范围。后续开发时可以根据一周的实际进度适当删减功能，但建议始终保留三个核心：**传感器状态监测、PC 上位机、RT-Thread 内核增强与实验验证。**