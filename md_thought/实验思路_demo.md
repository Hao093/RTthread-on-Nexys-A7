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

## **六、实现流程**

按依赖关系，从底层到上层推进，每一步都能独立验证。

### 阶段 0：环境确认（半天）

```
1. pio run && pio run -t upload 确认固件能烧录
2. 串口执行 adxl362_test，确认加速度计输出正常
3. 记录基线：固件大小、空闲 CPU 占用
```

**验证**：`adxl362_test` 输出 10 行数据 + `adxl362: done`。

### 阶段 1：传感器采集任务（1 天）

```
1. 新建 src/applications/bike_monitor.c
2. 创建采集线程（优先级 10，周期 10 ms = 100 Hz）
3. 采集线程读 adxl362_read()，打包成 sample 结构
4. 通过 rt_mq_send 发给消息队列
5. 先不接消费者，用 msh 命令 bike_stats 看队列计数
```

**线程设计**：

| 线程 | 优先级 | 周期 | 栈 | 职责 |
|---|---|---|---|---|
| `sensor` | 10 | 10 ms | 2048 | 读 ADXL362 → 消息队列 |
| `analyzer` | 12 | 事件驱动 | 2048 | 取消息 → 特征计算 → 状态判断 |
| `comm` | 15 | 20 ms | 2048 | 取结果 → UART 发送 |
| `trace` | 8 | 事件驱动 | 2048 | 取跟踪记录 → 批量发送 |
| `tshell` | 20 | — | 4096 | msh 命令 |

**验证**：`bike_stats` 显示队列里有数据，`sensor` 线程栈使用 < 50%。

### 阶段 2：状态识别（1 天）

```
1. 在 analyzer 线程里计算特征：
   - 合加速度 mag = sqrt(x²+y²+z²)
   - 动态加速度 = |mag - 1000|
   - 滑动窗口 RMS（窗口 10 个样本）
   - 峰值（窗口内最大 mag）
2. 状态机：
   - STILL:   |mag-1000| < 100 持续 > 500 ms
   - MOVING:  100 < |mag-1000| < 500
   - SHAKING: 峰值 > 1500
   - FALLING: mag < 500 持续 > 100 ms
   - IMPACT:  峰值 > 2000（单次）
3. 状态变化时：
   - 写 LED（状态编码）
   - 写七段数码管（合加速度 mg）
   - 生成事件，发给 comm 线程
```

**验证**：`bike_state` 命令显示当前状态；拨动板子看状态变化；LED 和数码管同步更新。

### 阶段 3：UART 通信协议（1 天）

```
1. 定义帧格式（见下）
2. comm 线程从消息队列取事件，打包成帧，通过 UART 发送
3. 加 CRC16 校验
4. PC 端写 Python 脚本解析帧，打印到终端
```

**帧格式**：

```
┌──────┬──────┬──────┬──────────┬──────┐
│ 魔数  │ 类型 │ 长度 │  载荷    │ CRC  │
│ 2 B   │ 1 B  │ 2 B  │  N 字节  │ 2 B  │
│ A5 5A │      │      │          │      │
└───────┴──────┴──────┴──────────┴──────┘
```

| 类型 | 载荷 | 说明 |
|---|---|---|
| `0x01` | `tick(4) x(2) y(2) z(2)` | 传感器样本 |
| `0x02` | `tick(4) state(1) mag(2)` | 状态变化 |
| `0x03` | `tick(4) type(1) mag(2)` | 异常事件 |
| `0x10` | `n(2) [from(1) to(1) tick(4) cycle(8)] * n` | 调度跟踪批量 |
| `0x11` | `thread(1) exec_cycles(8) max(8) avg(8)` | 性能统计 |

**验证**：PC 端 Python 脚本能解析出样本和事件。

### 阶段 4：内核调度跟踪（1 天）

```
1. 新建 src/rt-thread/trace.c（或 src/applications/trace.c）
2. 定义环形缓冲区（固定 256 条记录，每条 16 字节）
3. 注册 rt_scheduler_sethook(sched_hook)
4. sched_hook 里记录：from、to、tick、mcycle
5. trace 线程定期从环形缓冲区取数据，通过 comm 线程发出去
6. 加 msh 命令 trace_on / trace_off / trace_dump
```

**记录格式**：

```c
struct trace_rec {
    rt_uint8_t  from;      /* 线程 ID */
    rt_uint8_t  to;
    rt_uint16_t reason;    /* 切换原因（可选） */
    rt_tick_t   tick;
    rt_uint64_t cycle;
};
```

**注意**：钩子在中断上下文，**不能调用 `rt_kprintf`**，只能写内存。

**验证**：`trace_dump` 打印最近 10 条切换记录；PC 端能看到线程切换序列。

### 阶段 5：mcycle 性能统计（半天）

```
1. 在 sched_hook 里用 read_mcycle() 记录切换时刻
2. 计算每个线程的执行时间（两次切换之差）
3. 统计：最大、平均、采集周期偏差
4. 加 msh 命令 perf_dump
```

**验证**：`perf_dump` 显示各线程的执行时间统计。

### 阶段 6：优先级继承对比实验（1 天）

```
1. 在 rtconfig.h 加 RT_USING_PRIORITY_INHERIT 开关
2. 在 ipc.c 的 _rt_mutex_take 里用 #ifdef 包住继承代码
3. 写测试：3 个线程（L 持锁、H 等锁、M 忙等）
4. 编译两次：
   - 配置 A：RT_USING_PRIORITY_INHERIT 打开
   - 配置 B：关闭
5. 记录 H 的等待时间，对比
```

**验证**：配置 A 的 H 等待时间明显短于配置 B。

### 阶段 7：PC 上位机（1~2 天）

```
1. PySide6 界面：状态显示、实时曲线、事件列表
2. PySerial 接收帧，解析
3. PyQtGraph 画三轴加速度曲线
4. SQLite 保存历史记录
5. 显示内核监控（线程切换、执行时间）
```

**验证**：界面能实时显示数据，能回放历史记录。

### 阶段 8：整合与测试（1 天）

```
1. 所有功能一起跑，观察 CPU 占用、栈使用
2. 跑 4 个实验，记录数据
3. 写实验报告
```

## **七、时间安排（一周）**

| 天 | 内容 | 产出 |
|---|---|---|
| 第 1 天 | 阶段 0~1：环境确认 + 采集任务 | 采集线程能跑 |
| 第 2 天 | 阶段 2：状态识别 | 状态机 + LED/数码管 |
| 第 3 天 | 阶段 3：UART 协议 | PC 能收到数据 |
| 第 4 天 | 阶段 4~5：调度跟踪 + mcycle | 内核数据能输出 |
| 第 5 天 | 阶段 6：优先级继承实验 | 对比数据 |
| 第 6~7 天 | 阶段 7~8：PC 上位机 + 整合 | 完整 Demo |

**如果时间不够，优先级**：

1. **必须**：阶段 0~3（采集 + 状态识别 + UART）
2. **重要**：阶段 4~6（内核改动 + 实验）
3. **可选**：阶段 7（PC 上位机可以简化成命令行脚本）

## **八、关键风险与应对**

| 风险 | 影响 | 应对 |
|---|---|---|
| PC 上位机开发超时 | 演示效果差 | 先用 Python 命令行脚本验证协议，界面后补 |
| 内核改动引入 bug | 系统不稳定 | 每个改动单独提交，出问题能回滚 |
| 调度钩子影响实时性 | 采集周期偏差变大 | 钩子里只写内存，不做复杂计算 |
| `mcycle` 读取撕裂 | 统计错误 | 用 64 位防撕裂读法 |
| 优先级继承实验数据不明显 | 结论不清晰 | 调整 M 线程的忙等时间，让差异明显 |
| 时间不够 | 功能不全 | 按上面的优先级砍功能，保核心 |

## **九、一句话流程**

```
环境确认 → 采集线程 → 状态识别 → UART 协议 → 调度跟踪 → mcycle 统计
→ 优先级继承实验 → PC 上位机 → 整合测试
```

## **十、项目最终结构**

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