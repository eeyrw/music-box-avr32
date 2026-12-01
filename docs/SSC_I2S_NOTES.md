# SSC / I2S 说明：word period、通道对齐 与 UC3B errata

> 器件：AT32UC3B0512，`ssc_i2s` 驱动，`SSC_I2S_MODE_STEREO_OUT`（主机、仅发送）。
> 关联：时钟/采样率见 `docs/CLOCK_RESEARCH.md`；本文讲 I2S 帧与已知坑。

---

## 1. 关键参数：`frame_bit_res` = word period（WS 位时钟数）

`ssc_i2s_init(&SSC, Fs, data_bits, frame_bits, mode, pba_hz)` 中 `frame_bits` 就是 **word select 的位时钟宽度（word period）**。

驱动寄存器映射（master / STEREO_OUT）：

| 寄存器位 | 值 | 含义 |
|---|---|---|
| `TFMR.DATLEN` | `data_bit_res-1` (15) | 每声道数据位数 16 |
| `TFMR.FSLEN` | `frame_bit_res-1` (15) | WS 脉冲长度 16 个位时钟 |
| `TCMR.PERIOD` | `frame_bit_res-1` (15) | 每 `(PERIOD+1)*2 = 32` 位时钟出一次 WS |
| `TCMR.STTDLY` | 1 | WS 比 MSB 提前 1 位（I2S 要求） |
| `TFMR.FSOS` | `NEG_PULSE` | 左声道起始负脉冲 |
| `TCMR.START` | `DETECT_ANY_EDGE_TF` | 任意 WS 边沿启动 |
| `TCMR.CKO` / `FSDEN` | 连续时钟 / 0 | 持续输出位时钟、不用 FSD |

因此一帧 = 32 个位时钟，`Fs = PBA / (64 * DIV)`。

### 为什么 word period 必须 = data bits（16）
- `frame_bit_res` 同时决定 `FSLEN`（WS 脉宽）和 `TCMR.PERIOD`（帧长）。
- 驱动里位时钟 `bit_rate = 2 * Fs * frame_bit_res`；改 `frame_bit_res` 会**同时改变 Fs 和 WS 占空比**。
- 若 `frame_bit_res < data_bit_res`：WS 比数据字短 → 左右声道数据错位/重叠。
- 若把它当“32 bit”填 32：帧长和采样率都会翻倍/错位。

**结论：`frame_bit_res = data_bit_res = 16`，不要乱改。**

---

## 2. 已知问题一：PDCA 启动不同步 → 左右声道随机对调

AVR32788 §4.4.1 的原文工作区：

> “Wait for the next frame synchronization event **to avoid channel inversion** if the previous PDCA transfer is already completed.”

含义：**PDCA 的传输若在 SSC 帧（word period）中途启动，L/R 会被随机对调**。工作区是：启动前轮询 WS/TF 引脚，等一个完整帧边沿。

本工程 `main.c` 的 `wp_start_ssc_tx()` 实现了它：
```c
pdca_disable(0);
while (gpio_get_pin_value(TF_PIN));   // 等 WS 高
while (!gpio_get_pin_value(TF_PIN));  // 等 WS 低 = 新帧起点
pdca_enable(0);
pdca_enable_interrupt_reload_counter_zero(0);
```
- `pdca_disable(0)` 是新增的：让该函数也能安全用于“停止后重启”。
- 稳态下 PDCA 由 RCZ 中断里的 `pdca_reload_channel()` 重载，且半缓冲 512 halfword = 256 帧（偶数）→ 帧对齐，不会换声道。

---

## 3. 已做的加固：欠载自动恢复并对齐

新增（`main.c` 主循环顶部）：
```c
if (!pdca_get_channel_status(0)) {      // 通道停止（欠载/错误后自动禁用）
    pdca_init_channel(0, &PDCA_OPTIONS); // 重新装满起始状态
    BufferToggle = 0;
    RequireUpdate = 1;                   // 请求重新合成一块
    wp_start_ssc_tx();                   // 对齐 TF 再启动
}
```
- `pdca_get_channel_status()` 读 `SR.TEN`，为 0 表示通道已停。
- `pdca_init_channel()` 只配置不使能；`wp_start_ssc_tx()` 负责 TF 对齐 + 使能 + 打开 RCZ 中断。
- 效果：欠载不再只是“静音”，而是对齐到帧边界后恢复，避免随机换声道。
- `PDCA_OPTIONS` 已提升为文件作用域 `static const`，供初始化与恢复共用。

> 注意：恢复时会先播放一次（可能是旧的）`AudioBuffer`，随后同轮 `RequireUpdate` 重新合成覆盖；最多约一个半缓冲的过渡。

---

## 4. UC3B SSC errata 对照（当前配置全部不命中）

| Errata | 触发条件 | 本工程配置 | 是否命中 |
|---|---|---|---|
| TF 输出不正确 | `TFMR.FSOS = Driven Low/High during data transfer` | `FSOS = NEG_PULSE` | 否 |
| FS/FSD 延迟一个时钟 | `CKDIV + START on FS edge/level + FSDEN=1 + CKO 门控` | `CKO=连续, FSDEN=0` | 否 |
| TD 额外延迟 2–3 系统时钟 | `START=Receive Start, STTDLY>0, RCMR.START=edge` | `START=DETECT_ANY_EDGE_TF` | 否 |

即驱动选择的 `FSOS=NEG_PULSE / CKO=连续 / FSDEN=0 / START=任意边沿 TF` 组合恰好绕开全部 I2S 相关 errata。
手动改这些位（尤其把 FSOS 改成“驱动低/高电平”、或把 CKO 换成门控时钟）才会踩雷。

---

## 5. 检查清单

- [x] `frame_bit_res == data_bit_res == 16`
- [x] `STTDLY = 1`（I2S 一位提前）
- [x] `FSOS = NEG_PULSE`（避开 errata）
- [x] `CKO` 连续、`FSDEN = 0`（避开 errata）
- [x] PDCA 启动前 TF 对齐（首次 + 欠载重启）
- [x] 半缓冲大小是偶数个 halfword（帧对齐）
- [ ] 上板用示波器确认 WS 占空比 50%、数据相对 WS 延迟 1 位

---

## Sources

- AVR32788: How to use the SSC in I2S mode (doc32127) — `frame_bit_res` 定义、§4.4.1 通道反转工作区
- AT32UC3B Summary Datasheet (32059) — SSC errata
- ASF `ssc_i2s` / `pdca` 驱动源码
