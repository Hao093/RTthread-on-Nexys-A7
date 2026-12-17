# 实验四：共享单车状态监测 Demo

## 实验目标

在 RVFPGA + RT-Thread 平台上实现一个桌面式「共享单车智能状态监测」Demo。开发板模拟车载终端，用板载 ADXL362 采集三轴加速度，RT-Thread 完成采集、状态识别、异常检测与通信，PC 上位机负责可视化。

本实验分多个阶段推进，**当前完成阶段 1（传感器采集任务）**。

## 硬件限制与扩展

### 只有加速度计，没有陀螺仪

开发板板载的是 **ADXL362 三轴加速度计**（SPI），**没有陀螺仪**。

| 能力 | 需要陀螺仪吗 | 说明 |
|---|---|---|
| 静止检测 | ❌ 不需要 | `|mag - 1000| < 阈值` |
| 运动检测 | ❌ 不需要 | `|mag - 1000| > 阈值` |
| 振动 / 颠簸检测 | ❌ 不需要 | 滑动窗口 RMS、峰值 |
| 冲击检测 | ❌ 不需要 | 峰值 > 阈值 |
| 跌落检测 | ❌ 不需要 | `mag < 500` 持续 > 100 ms |
| 静态倾倒检测 | ❌ 不需要 | 静止时重力方向变化 |
| 姿态角（俯仰/横滚） | ❌ 不需要 | `atan2(y,z)`、`atan2(x,z)`，静止时准 |
| 动态倾倒检测 | ⚠️ **需要** | 运动时无法区分重力与加速度 |
| 航向角（偏航） | ✅ **需要** | 加速度计测不了 |
| 旋转速度 | ✅ **需要** | 加速度计测不了 |
| 轨迹积分 | ✅ **需要** | 两次积分误差累积 |

### 本 Demo 的范围

**能做的**：

- 静止 / 运动 / 振动 / 冲击 / 跌落检测
- **静态**倾倒检测（静止时 Z 轴从 +1000 变成 < 500）
- 姿态角（静止时）

**不能做的（作为后续扩展）**：

- 动态倾倒检测
- 航向角、旋转速度
- 轨迹积分

### 验收时的说明

> 当前硬件只有 ADXL362 加速度计，没有陀螺仪。因此：
>
> - ✅ 静止/运动/振动/冲击/跌落检测：完全可行
> - ⚠️ 倾倒检测：仅限静态（静止时），动态时加速度计无法区分重力与运动加速度
> - ❌ 航向角、旋转速度、轨迹：需要陀螺仪，作为后续扩展
>
> 后续扩展方案：增加陀螺仪（如 MPU6050 通过 I2C，或 L3GD20 通过 SPI），
> 用互补滤波或卡尔曼滤波融合加速度计和陀螺仪数据。

### 其他硬件限制

| 限制 | 说明 |
|---|---|
| 无 MMU | 只有 PMP，不能做进程隔离 |
| 无以太网 | 只能 UART 到 PC 网关 |
| 无 I2C 控制器 | 温度传感器 ADT7420 用不了 |
| SPI Flash 未驱动 | 可以补驱动（约 150 行） |
| 单核 | 无 SMP |

## 当前进度

| 阶段 | 内容 | 状态 |
|---|---|---|
| 0 | 环境确认（`adxl362_test`） | ✅ 完成 |
| 1 | 传感器采集任务 + 消息队列 | ✅ 完成 |
| 2 | 状态识别（特征 + 状态机） | ⬜ 待做 |
| 3 | UART 通信协议 | ⬜ 待做 |
| 4 | 内核调度跟踪 | ⬜ 待做 |
| 5 | `mcycle` 性能统计 | ⬜ 待做 |
| 6 | 优先级继承对比实验 | ⬜ 待做 |
| 7 | PC 上位机 | ⬜ 待做 |
| 8 | 整合与测试 | ⬜ 待做 |

## 阶段 1：传感器采集任务

### 数据流

```
ADXL362 (SPI) ──> bike_sensor 线程 (100 Hz) ──> 消息队列 ──> (analyzer，阶段 2)
```

### 线程参数

| 线程 | 优先级 | 周期 | 栈 | 时间片 |
|---|---|---|---|---|
| `bike_sensor` | 10 | 10 ms (100 Hz) | **3072** | 10 |

### 消息队列

| 参数 | 值 |
|---|---|
| 名称 | `bike_mq` |
| 消息大小 | `sizeof(struct bike_sample)` = 12 字节 |
| 深度 | 16（约 160 ms 缓冲） |
| 策略 | `RT_IPC_FLAG_FIFO` |

### 样本结构

```c
struct bike_sample
{
    rt_int16_t x;       /* 单位 mg */
    rt_int16_t y;
    rt_int16_t z;
    rt_tick_t  tick;    /* 采样时的系统 tick */
};
```

### 采集循环

```c
while (bike_running)
{
    if (adxl362_read(&raw) == RT_EOK)
    {
        s.x = adxl362_to_mg(raw.x);
        s.y = adxl362_to_mg(raw.y);
        s.z = adxl362_to_mg(raw.z);
        s.tick = raw.tick;
        bike_samples++;
        if (rt_mq_send(bike_mq, &s, sizeof(s)) != RT_EOK)
            bike_dropped++;      /* 队列满则丢弃并计数 */
    }
    rt_thread_mdelay(10);        /* 100 Hz */
}
```

### msh 命令

| 命令 | 作用 |
|---|---|
| `bike_start` | 初始化 ADXL362，创建队列和采集线程 |
| `bike_stop` | 停止采集，删除队列 |
| `bike_stats` | 显示计数、队列占用、栈使用 |

## 实测结果

```
msh > bike_start
bike: init adxl362...
bike: adxl362 ok
bike: mq ok
bike: thread created
bike_sensor: entered
bike: sensor started (100 Hz)

msh > bike_stats
bike monitor: running
  samples: 568
  dropped: 552
  mq: 16/16
  sensor stack: 1728/2048
```

### 数据解读

| 项 | 值 | 说明 |
|---|---|---|
| `samples` | 568 | 约 5.7 秒，100 Hz 正常 |
| `dropped` | 552 | **预期**：没有消费者，队列满后丢弃 |
| `mq` | 16/16 | 队列满 |
| `sensor stack` | 1728/2048 | **84%，偏高** |

### 栈大小调整

`sensor stack: 1728/2048` 说明栈使用率 **84%**，剩余仅 320 字节。

调用链：

```
bike_sensor_entry
  → adxl362_read
      → adxl362_read_burst
          → spi_accel_xfer
              → spi_accel_xfer_locked
                  → spi_accel_xfer_byte
```

加上出错路径的 `rt_kprintf`，余量太小。**已将 `BIKE_SENSOR_STACK` 从 2048 改为 3072**，使用率降到约 56%。

## 踩坑记录

### 1. `bike_start` 偶尔卡在 `adxl362_init`

**现象**：`bike_start` 有时卡在 `bike: init adxl362...` 之后，进入 `pspDefaultEmptyIntHandler_isr`。

**原因**：`adxl362_init` 里调用 `rt_thread_mdelay(20)`，会挂起 shell 线程并触发调度。在 SPI 初始化中途让出调度器，偶尔会跑进 PSP 默认中断处理函数。

**修复**：把 `adxl362_init` 里的 `rt_thread_mdelay` 改成**忙等**：

```c
for (volatile int i = 0; i < 1000000; i++) { }
```

**影响**：初始化期间 CPU 被占用约 20 ms，但只执行一次，不影响后续采集。

### 2. 诊断命令

加了两个诊断命令，不挂调试器也能看问题：

| 命令 | 作用 |
|---|---|
| `bike_diag` | 读 `mcause`/`mepc`/`mtval`/`mstatus` |
| `bike_irq` | 打印机器定时器中断处理函数，与默认值对比 |

**实测**：

```
msh > bike_diag
mcause  = 0x80000007
mepc    = 0x00003CCC
mtval   = 0x00000000
mstatus = 0x00001888
  -> interrupt 7

msh > bike_irq
g_fptrIntMTimerIntHandler = 0x00002c8c
  (default empty handler = 0x0000dea0)
  (rt_hw_timer_isr        = 0x00002c8c)
```

**`mcause = 0x80000007` 是机器定时器中断**（正常 1 ms tick），`mepc = 0x3CCC` 在 `msh_split`（shell 解析命令时）。

**`bike_irq` 显示处理函数正确**（指向 `rt_hw_timer_isr`），说明注册没问题。

### 3. 烧录慢的问题

`pio run -t upload` 用 `load_image`，因为 ELF 的 `PSP_DATA_SEC` 在 `0x04000010`，`FileSiz` 变成 64 MB，**烧录很慢**。

**最快的烧录方式**：VS Code 的 `PIO Debug`（GDB 的 `load`，按段加载，约 8 秒）。

## 文件清单

| 文件 | 说明 |
|---|---|
| `src/applications/bike_monitor.c` | 采集任务 + 消息队列 + 3 个 msh 命令 |
| `src/applications/bike_diag.c` | 诊断命令（`bike_diag`、`bike_irq`） |

## 下一步：阶段 2

```
1. 创建 analyzer 线程（优先级 12）
2. 从消息队列取样本
3. 计算特征：合加速度、动态加速度、RMS、峰值
4. 状态机：STILL / MOVING / SHAKING / FALLING / IMPACT
5. 状态变化时：写 LED、数码管、生成事件
```

**约 250 行**