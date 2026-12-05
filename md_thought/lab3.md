# 实验三：开关模拟数据 + 压缩 + 加密

## 实验目标

在 Nexys A7 + SweRV EH1 平台上，用板载拨码开关模拟数据源，实现一条完整的
"采集 → 压缩 → 加密 → 解密 → 解压 → 校验" 链路，并在串口输出每一阶段的
数据，验证算法正确性。

> 说明：板载 ADXL362 加速度计的 SPI 通路（`0x80001100`）在本板卡上无响应
> （MISO 恒为 `0xFF`，疑似 PMOD JC 供电问题），因此本实验改用拨码开关产生
> 模拟数据。SPI 驱动代码保留在仓库中，硬件恢复后可直接复用。

## 实现思路

整个实验拆成三个互不依赖的模块：数据源、压缩、加密，再用一条主流程把它们串起来，这样每一段都可以单独验证。数据源取 16 位拨码开关，16 个开关各占 1 bit，把每个 bit 扩展成 4 个字节（0x00 或 0xFF），得到 64 字节样本。这样扩展是**为了体现压缩功能而人为构造的模拟数据**：如果只把 16 个开关直接打包成 2 字节，RLE 压缩后仍是 2 字节，看不出任何效果；扩展成长重复序列后，压缩率才明显（实测 64 字节可压到 10 字节）。压缩选 RLE 游程编码，格式是 `[重复次数][值]`，实现只有几十行，对开关产生的重复数据压缩率很高，而且解压无状态、O(n)，适合资源受限的 MCU。加密选 AES-128 ECB，按 FIPS-197 标准实现，用官方测试向量验证正确性。

链路上有两个容易出错的地方需要专门处理：一是 AES 要求输入长度是 16 的倍数，所以压缩后要补零，但补零字节不是 RLE 数据，解码时必须只用压缩后的真实长度而不是补零后的长度；二是 RT-Thread 的 klibc 格式化器在 `%%` 之后会截断输出，所以输出里改用英文单词 `percent`。另外考虑到每秒定时打印会把串口刷屏，演示模式改成开关值变化时才触发，不动开关时完全静默。

## 执行流程简述

在串口输入 `enc_once` 后，程序先读取当前 16 位开关值，把每个 bit 重复 4 次生成 64 字节样本；接着调用 `rle_encode` 压缩，得到 2~128 字节的 packed 数据；然后把 packed 数据补零到 16 的倍数，用预先扩展好轮密钥的 AES-128 加密得到密文；随后立刻解密回 roundtrip 缓冲区，只用 `packed_len` 调用 `rle_decode` 还原成 64 字节，与原始 plain 做 `memcmp` 校验，结果打印为 `round trip: OK/FAILED`。整个过程在调用线程里同步执行，完成后把开关值写到 LED、把压缩后字节数写成 BCD 写到七段数码管，再打印 plain / packed / cipher 三组十六进制数据。

`enc_demo` 则是把上述流程放进一个线程，每 50 ms 轮询一次开关，只有开关值与上次不同（或首次运行）时才执行一轮，避免开关不动时反复打印相同内容；再次输入 `enc_demo` 会清除运行标志让线程自然退出。`enc_test` 不涉及硬件，只用 FIPS-197 的标准向量跑一次加解密，用于快速确认算法实现没有退化。

## 硬件与软件环境

| 项目 | 内容 |
|---|---|
| 开发板 | Digilent Nexys A7（RVfpga 参考设计） |
| CPU | SweRV EH1，RV32IMAC，50 MHz |
| 内存 | 64 MB DDR（程序运行于 `0x00000000`） |
| RTOS | RT-Thread 5.1.0 |
| 数据源 | SW0~SW15 拨码开关（`0x80001400` 高 16 位） |
| 输出 | UART 115200，LED（`0x80001404`），七段数码管（`0x80001038/0x8000103C`） |

## 目录结构

```
lib/crypto/aes128.h          AES-128 接口
lib/crypto/aes128.c          AES-128 实现（FIPS-197）
lib/compress/rle.h           RLE 接口
lib/compress/rle.c           RLE 实现
src/applications/enc_demo.c  实验应用 + msh 命令
include/drivers/board/drv_spi_accel.h   加速度计 SPI 驱动头文件（备用）
src/drivers/board/drv_spi_accel.c       加速度计 SPI 驱动（备用）
```

## 算法实现

### 1. AES-128（FIPS-197）

纯软件实现，约 330 行，包含：

- 密钥扩展（44 个 32 位字，11 组轮密钥）
- 10 轮加密：SubBytes / ShiftRows / MixColumns / AddRoundKey
- 10 轮解密：逆变换
- ECB 模式封装

**状态按列主序存储**：`state[4*c + r]`，与 FIPS-197 一致。

**正确性验证**：使用 FIPS-197 Appendix C.1 官方测试向量

```
key       2b7e151628aed2a6abf7158809cf4f3c
plaintext 3243f6a8885a308d313198a2e0370734
cipher    3925841d02dc09fbdc118597196a0b32
```

实测输出与标准答案**逐字节一致**。

### 2. RLE 游程编码

格式：`[重复次数][值]`，每个 run 最多 255 字节。

- 最坏情况 2 倍膨胀（数据完全随机）
- 最好情况 128:1（长重复序列）
- 解压是 O(n)，无状态，适合嵌入式

## 数据流

```
SW0~SW15（16 位）
    │  每个 bit 重复 4 次
    ↓
plain（64 字节）
    │  rle_encode
    ↓
packed（2 ~ 128 字节）
    │  补 0x00 到 16 的倍数
    ↓
cipher_input（16 ~ 128 字节）
    │  AES-128 ECB 加密
    ↓
cipher（16 ~ 128 字节）
    │  AES-128 解密
    ↓
roundtrip（16 ~ 128 字节）
    │  rle_decode（只用 packed_len，忽略补零）
    ↓
decoded（64 字节） ──memcmp──> plain
```

### 关键点：解码只用 `packed_len`

补零是为了满足 AES 的 16 字节块要求，这些 `0x00` **不是 RLE 数据**。
如果一起传给 `rle_decode`，`00 00` 会被当成 "run=0 的非法数据"，导致解码失败。

因此：

```c
restored_len = rle_decode(enc_roundtrip, (rt_size_t)packed_len,
                          enc_decoded, sizeof(enc_decoded));
```

同时 `enc_decoded` 使用**独立缓冲区**，避免 `rle_decode` 读写重叠。

## 显示

| 外设 | 内容 |
|---|---|
| LED（16 位） | 开关原始值 `SW` |
| 七段数码管 | 压缩后字节数（BCD，两位数） |

## msh 命令

### `enc_test` — 算法自检

使用 FIPS-197 标准向量验证 AES 加解密，输出 `aes128: PASS/FAIL`。

### `enc_once` — 单次完整流程

读取当前开关值，跑一次完整链路，打印三组十六进制数据 + 压缩率 + 校验结果。

### `enc_demo` — 边沿触发的持续演示

- 启动后**立即**跑一次
- 之后每 50 ms 轮询开关，**只有开关值变化时才触发**一次完整流程
- 再次输入 `enc_demo` 停止

**为什么改成边沿触发**：定时触发（每秒一次）会在开关不动时反复打印相同的
三十多行十六进制数据，串口被刷屏。边沿触发后，不动开关时完全静默。

## 实测结果

开关 `SW0` 与 `SW3` 拨上（`SW = 0x0088`）：

```
--- enc round: SW=0x0088 ---
plain  (64):
  00 00 00 00 00 00 00 00 00 00 00 00 FF FF FF FF
  00 00 00 00 00 00 00 00 00 00 00 00 FF FF FF FF
  00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
  00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
packed (10):
  0C 00 04 FF 0C 00 04 FF 20 00
cipher (16):
  FC E6 A0 C4 BF 81 7A 7D 09 4E A5 FA 20 BE 70 D5
ratio: 64 -> 10, saved 84.3 percent
round trip: OK
```

### 逐段解读

**plain**：`SW3` 和 `SW7` 为 1，每个 bit 扩展成 4 字节，所以第 13~16 和第
29~32 字节为 `FF`，其余为 `00`。

**packed**：RLE 编码

| 段 | 含义 | 输出字节 |
|---|---|---|
| `0C 00` | 12 个 0x00 | 1~12 |
| `04 FF` | 4 个 0xFF | 13~16（SW3） |
| `0C 00` | 12 个 0x00 | 17~28 |
| `04 FF` | 4 个 0xFF | 29~32（SW7） |
| `20 00` | 32 个 0x00 | 33~64 |

合计 12+4+12+4+32 = 64 字节，压缩率 **64 → 10（节省 84.3%）**。

**cipher**：10 字节补零到 16 字节后 AES-128 加密，密文与明文无任何可见关联。

**round trip: OK**：解密 → 解压 → 与原文 `memcmp` 一致。

## 验证矩阵

| 验证项 | 方法 | 结果 |
|---|---|---|
| AES 正确性 | FIPS-197 C.1 向量 | PASS |
| AES 可逆 | 加密后解密比对 | PASS |
| RLE 正确性 | 全 0 / 交替 / 伪随机三种模式 | PASS |
| RLE 可逆 | 编码后解码比对 | PASS |
| 补零不影响解码 | 用 `packed_len` 而非 `cipher_len` | PASS |
| 端到端链路 | `enc_once` 的 `round trip` | OK |
| 边沿触发 | 不动开关时无输出 | 验证通过 |

## 踩坑记录

### 1. SPI 寄存器地址是 8 字节间隔，不是 4 字节

`swervolf_core.v` 中的地址译码：

```verilog
.adr_i (wb_m2s_spi_accel_adr[2] ? 3'd0 : wb_m2s_spi_accel_adr[5:3])
```

`simple_spi` 的 `adr_i` 只有 3 位，取的是 `byte_offset >> 3`：

| 寄存器 | 正确偏移 |
|---|---|
| SPCR | `0x00` |
| SPSR | `0x08` |
| SPDR | `0x10` |
| SPER | `0x18` |
| SPSSR | `0x20` |

最初按 4 字节间隔写，导致所有寄存器读写错位，`SPCR` 读回 `0x10`（SPE 未置位）。

### 2. SPIF 只能通过写 SPSR 清除

```verilog
spif <= (tirq | spif) & ~(wr_spsr & dat_i[7]);
```

单纯读 SPSR **不会**清零 SPIF，必须写 `SPSR = 0x80`。

### 3. SPER[7:6] 是中断触发计数，必须为 0

`tirq = ~|tcnt & rfwe`，如果 `SPER[7:6]` 非 0，SPIF 要等 `icnt+1` 个字节才置位，
轮询 SPIF 会超时。

### 4. 加速度计无响应

`spi_accel_test` 读 ADXL362 的 `PARTID` 得到 `0xFF`，说明 MISO 被上拉、
芯片未驱动总线。`SPCR=0x50`、`SPSR=0x05`、`ret=4` 都正确，说明 SPI 控制器
本身工作正常，问题在外部器件（疑似 PMOD JC 供电）。

### 5. `%%` 导致输出截断

`rt_kprintf("... (%d%%)\n", ...)` 在 RT-Thread 的 klibc 格式化器上会截断，
`%` 之后的内容（包括 `\n`）全部丢失。改用英文单词 `percent` 规避。

### 6. 补零字节被误当 RLE 数据

最初用 `cipher_len`（含补零）调用 `rle_decode`，`00 00` 被解析成非法 run，
导致 `round trip: FAILED`。修复为只用 `packed_len`。

## 性能

| 操作 | 数据量 | 说明 |
|---|---|---|
| RLE 编码 | 64 字节 | O(n)，纯内存操作 |
| AES-128 加密 | 16 字节 | 10 轮，约几百个周期 |
| 完整一轮 | 64 字节 | 远小于 1 ms（50 MHz） |

对 1 Hz 的演示频率，CPU 占用可以忽略。

## 后续可扩展

1. **CBC 模式**：加 IV，避免相同明文产生相同密文
2. **UART 帧格式**：加魔数 / 长度 / CRC，方便 PC 端解析
3. **PC 端解密脚本**：Python 实现同样的 AES + RLE，验证端到端
4. **恢复加速度计**：硬件修复后，把数据源从开关换成 ADXL362

## 主要代码

- [`lib/crypto/aes128.c`](../lib/crypto/aes128.c)
- [`lib/compress/rle.c`](../lib/compress/rle.c)
- [`src/applications/enc_demo.c`](../src/applications/enc_demo.c)