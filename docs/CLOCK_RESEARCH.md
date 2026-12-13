# 时钟研究：I2S(SSC) 采样率 + USB 48 MHz 同时满足

> 器件：AT32UC3B0512。目标：既让 I2S 出**精确 32.000 kHz**，又让 USB 出**精确 48.000 MHz**。
> 本文汇总公式、实测/推导数值、PLL 硬件约束、候选中频晶振、配置与验证方法。

---

## 1. 时钟树

```
OSC0 (0.4–20 MHz 晶振) ──┬─► PLL0 ──► 主时钟 ──► CPU/HSB/PBA/PBB ──► SSC(I2S) 位时钟
                         │                                DIV(CMR) + Nch + Bits ──► Fs
                         └─► PLL1 ──► GCLK_USBB(直通) ──► USBB 需要 48.000 MHz
```

- UC3B 有 **两个独立 PLL（PLL0/PLL1）**，都可从同一颗 OSC0 取源 → I2S 与 USB 可各自独立满足。
- CPU/HSB 最高 60 MHz；PBA ≤ CPU。
- USB 时钟 `sysclk_enable_usb()` → `genclk_enable_config(GCLK_USBB, CONFIG_USBCLK_SOURCE, CONFIG_USBCLK_DIV)`。

---

## 2. I2S / SSC 采样率

驱动 `ssc_i2s.c`：
```
bit_rate = 2 * Fs * frame_bits          帧位宽（本板 16 位/声道）
DIV      = (PBA + bit_rate) / (2 * bit_rate)      // 整数除法
Fs       = PBA / (2 * DIV * Nch * Bits)
```
本板 I2S 到 DAC（MAX98357A）是**立体声 16-bit**：`Nch=2, Bits=16` → `Fs = PBA/(64*DIV)`，
即满足精确 Fs 需要：**PBA = 64 * Fs * DIV = 2,048,000 * DIV**（PBA 必须是 2.048 MHz 的整数倍）。

> 注：USB 音频本身是**单声道**采集；I2S→DAC 仍是立体声（L/R 相同）。

### 历史：Rev1（8 MHz 晶振，已不再使用）
- PLL0：OSC0 8 MHz × mul6/div1，VCO 48<80，mul6≤8 → ×2 → VCO 96，输出 **48 MHz**（PBA）。
- `bit_rate=2·32000·16=1.024 MHz` → `DIV=(48e6+1.024e6)/2.048e6=23.94 → 23`。
- **实际 Fs = 48e6/(2·23·2·16) = 32,608.7 Hz**，比 32 kHz 高 **+1.90%**（≈ +0.33 半音）。

### 为什么 8 MHz 拿不到精确 32 k
需要 PBA 为 2.048 MHz 整数倍；而 8 MHz 经整数 PLL（mul≤16, div≤15, 可再 /2）无法落在 2.048 MHz 的整数倍上（48/2.048 = 23.4375，非整数；穷举无解）。

---

## 3. USB 时钟

- `genclk_config_set_divider()`：`divider==1` → **直通**；`divider>1` → 实际分频 `2*(DIV+1)`（偶数）。
- 本工程 `CONFIG_USBCLK_DIV = 1` → **GCLK_USBB = PLL1 直通** → **PLL1 必须精确 48.000 MHz**。
- `conf_clock.h` 注释 `/* Fusb = Fsys/(2^USB_div) */` 是误导；实际 DIV=1 即不分频。

---

## 4. PLL 硬件约束（关键，决定可行晶振）

- PLL 输出频率 = `FOSC * mul / div`（ASF `pll_config_init` 语义），`mul∈[3,16]`, `div∈[1,15]`。
- **硬件 VCO 必须 80–240 MHz**。PLL 输出 = VCO 或 VCO/2（PLLOPT[1]），故 **有效输出范围 40–240 MHz**。
- 本应用两个 PLL 目标都 <80 MHz（USB=48、PBA≤60），因此必须走 **VCO/2** 路径：
  ASF 只在 `输出<80MHz 且 mul≤8` 时自动 ×2 并对折输出。
  → **两个 PLL 的 mul 都必须 ≤8**，否则 VCO 低于 80 MHz 硬件不保证锁定。
- CPU 最高 60 MHz（决定 PBA 上界）。

---

## 5. 是否一颗晶振能同时精确满足（结论）

要求同时存在：
- PLL1：`FOSC*mul1/div1 = 48.000 MHz`（mul1≤8）
- PLL0：`FOSC*mul0/div0 = 2.048 MHz × D`，`D∈[20,29]`（PBA 40.96–59.39 MHz），mul0≤8
  （SSC `DIV=D`，精确 Fs=32000.000）

穷举 0.4–20 MHz 内常见晶振：**只有 19.2 MHz 同时满足两条**。

---

## 6. 候选晶振清单（OSC0：0.4–20 MHz）

| 晶振 | USB 48M 精确 | I2S 32k 精确 | 配置 | 说明 |
|------|:---:|:---:|---|---|
| **19.2 MHz** | ✅ | ✅ | PLL1 5/2=48；PLL0 8/3=51.2，SSC DIV25 | **两者兼顾，首选** |
| 16 MHz | ✅ | ❌ | PLL1 3/1=48 | 很常见；I2S 偏差，靠 adaptive/重采样 |
| 12 MHz | ✅ | ❌ | PLL1 4/1=48 | 极常见；I2S 偏差 |
| 8 MHz（现状） | ✅ | ❌ | PLL1 6/1=48 | I2S≈32.6k(+1.9%) |
| 12.288 MHz | ❌ | ✅ | PLL0 4/1=49.152，SSC DIV24 | 常见音频晶振；USB 整数 PLL 出不了 48 |
| 16.384 MHz | ❌ | ✅ | PLL0 3/1=49.152，SSC DIV24 | USB 不行 |
| 8.192 MHz | ❌ | ✅ | PLL0 6/1=49.152，SSC DIV24 | USB 不行 |
| 6.144 MHz | ❌ | ✅ | PLL0 8/1=49.152，SSC DIV24 | USB 不行 |

> 24 / 25 / 38.4 MHz 超出 OSC0 的 20 MHz 上限，不可用。

---

## 7. 推荐：19.2 MHz 的配置

`user_board.h`：
```c
#define FOSC0            19200000
#define BOARD_OSC0_HZ    19200000
// OSC0_STARTUP 按晶振规格设置
```

`conf_clock.h`（**必须显式写比例，不要用 48000000/BOARD_OSC0_HZ 的整数除法**）：
```c
#define CONFIG_SYSCLK_SOURCE      SYSCLK_SRC_PLL0
#define CONFIG_PLL0_SOURCE        PLL_SRC_OSC0
#define CONFIG_PLL0_MUL           8          // 19.2 * 8/3 = 51.2 MHz (VCO 102.4 /2)
#define CONFIG_PLL0_DIV           3
#define CONFIG_PLL1_SOURCE        PLL_SRC_OSC0
#define CONFIG_PLL1_MUL           5          // 19.2 * 5/2 = 48.0 MHz (VCO 96 /2)
#define CONFIG_PLL1_DIV           2
#define CONFIG_USBCLK_SOURCE      USBCLK_SRC_PLL1
#define CONFIG_USBCLK_DIV         1          // 直通 -> 48 MHz
#define CONFIG_SYSCLK_CPU_DIV     0          // CPU = 51.2 MHz (<60)
#define CONFIG_SYSCLK_PBA_DIV     0          // PBA = 51.2 MHz
```
结果：
- PBA = 51.2 MHz → SSC `DIV=(51.2e6+1.024e6)/2.048e6=25.5→25` → **Fs = 51.2e6/(64·25) = 32000.000 Hz**。
- PLL1 = 48.000 MHz → USB 精确。
- CPU 51.2 MHz < 60 MHz；Flash 需 1 wait state（ASF `flash_set_bus_freq()` 自动处理）。

> 坑：`conf_clock.h` 原有 `#define CONFIG_PLL0_MUL (48000000UL / BOARD_OSC0_HZ)` 在 19.2 MHz 下会截断成 2，必须改成上面的显式比值。

---

## 8. 其它路线

- **只用精确 USB、I2S 近似**：保持/选 8、12、16 MHz；软件侧 USB 音频用 adaptive（按 SOF 微调 32/33 样本）已能工作，但录音音高会随 I2S 实际率略偏（8 MHz 时 +1.9%）。
- **只用精确 I2S、USB 另想**：12.288/6.144/8.192/16.384 MHz；USB 需手动设 PLLOPT 输出÷2 或外置时钟，非即插即用。
- **连 44.1k/48k 也要精确**：单颗无解，需**双晶振**（音频 11.2896/12.288 MHz 给 PLL0 + 12 MHz 给 PLL1 出 USB 48 MHz），同老 EVK1105 做法。
- **外部时钟合成器**（CS2200 之类）：任意精确频率、1:1，但加 BOM。

---

## 9. 验证方法（上板）

1. 用示波器/频率计量 SSC `TX_CLOCK`/`TX_FRAME_SYNC`（或 LB 上 MCLK），确认帧同步 = 32.000 kHz。
2. 用逻辑分析仪/示波器量 USB 相关时钟或直接看能否枚举（时钟错则枚举失败/不稳）。
3. 录音后用音频软件测一段已知音高的偏差，换算采样率误差（ppm）。
4. 读 `sysclk_get_pba_hz()`/`sysclk_get_cpu_hz()` 打印核对（调试串口）。

---

## 10. 当前实现状态（Rev2，19.2 MHz）

- 硬件已改为 **19.2 MHz 晶振**；8 MHz 方案不再使用。
- USB 时钟：PLL1 = 19.2 × 5 / 2 = **48.000 MHz**（直通 GCLK_USBB）。
- I2S 采样率：PLL0 = 19.2 × 8 / 3 = **51.2 MHz**，SSC DIV=25 →
  `Fs = 51.2e6 / (64 × 25) = 32000.000 Hz`。运行时 `CPU=51200000` 已验证。
- UAC1 音频端点：**Asynchronous IN**（`bmAttributes=0x05`），`tSamFreq=32000`，
  `wMaxPacketSize=66`。31/32/33 样本帧只用于吸收主机 SOF 与 I2S 的 ppm 级漂移，
  正常以 32 样本/帧为主，无反馈端点。

---

## 11. 硬件 Rev2（19.2 MHz 晶振）实施记录

- 已按第 7 节配置：`CONFIG_PLL0_MUL=8/DIV=3`、`CONFIG_PLL1_MUL=5/DIV=2`、
  `CONFIG_USBCLK_DIV=1`。
- AS 描述符 `tSamFreq=32000`，`udi_audio.c` 为 1:1、无重采样；水位 PI 作为 ppm 级兜底保留。
- 实测 30 s MIDI 录音：31/32/33 包分布 695/28217/1080，ring 水位稳定在 ≈1150，
  underrun/drop/epfail 均为 0。

