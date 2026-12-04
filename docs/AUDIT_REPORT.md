# music-box-avr32 审计报告与修复记录

> 目标 MCU：AT32UC3B0512（512 KB Flash / 96 KB SRAM，AVR32 UC3B）
> 工具链：Atmel Studio 7.0 / avr32-gcc 4.4.7
> 音频：软件波表合成 → SSC(I2S) 32 kHz / 16-bit 立体声 → 外部 I2S DAC/功放 (MAX98357A)
> 时钟：OSC0 8 MHz → PLL0 ≈ 48 MHz（CPU/PBA）；PLL1 供 USB

本文档记录一次完整代码审计的结论、已应用的修复、以及在真实编译产物中的验证证据。

---

## 1. 构建与验证方式

### 1.1 命令行无界面构建（Atmel Studio 7）

```bat
D:\Atmel\Studio\7.0\AtmelStudio.exe "<...>\music-box-avr32.atsln" ^
    /rebuild Debug /project music-box-avr32 /out build.log
```

- 配置名：`Debug`（解决方案里是 `Debug|AVR`）。
- `/rebuild` 全清理重建；增量用 `/build`。
- 退出码 0 = 成功；`/out` 写入构建日志。
- Studio 内部实际调用 `D:\Atmel\Studio\7.0\shellUtils\make.exe all`，并会依据 `.cproj` 的 `@(Compile)` 列表重新生成 `Debug/Makefile`。

### 1.2 最近一次验证结果

- `========== Rebuild All: 1 succeeded, 0 failed, 0 skipped ==========`
- `text 219620 / data 1284 / bss 7064`
- `Program Memory Usage: 220904 bytes (42.1%)`

---

## 2. 审计发现与状态

| # | 级别 | 位置 | 问题 | 状态 |
|---|------|------|------|------|
| 1 | P0 | `Synth_avr32.S` 输出饱和 | 正向上限写成 `32768`，`st.h` 后成为 `-32768`，正峰翻转 → 严重破音 | **已修复** |
| 2 | P1 | `Synth_avr32.S` 波表回绕 | `brhs`（>=）导致 `pos==len<<8` 不回绕，插值读越界一个半字；与 C 参考 `>=` 不一致 | **已修复** |
| 3 | P1 | `main.c` `SSCInit` | PDCA 的 RCZ 中断在 INTC 向量注册之前使能；起始 TCRR=0 时立即触发，可能跳到未配置向量 | **已修复** |
| 4 | P2 | 构建 / `EnvelopeTable.h` | `AlgorithmTest.c` 被编入固件（拉入无谓代码/告警）；`EnvelopeTable` 声明与定义 const 不一致 | **已修复** |
| 5 | P1 | `main.c` `ADCInit` | ADC 时钟 `PRESCAL=1` 按“12 MHz CPU”旧假设配置，实际 PBA≈48 MHz → `f_ADC=12 MHz`，超过 datasheet 10-bit 的 5 MHz 上限 2.4× | **已修复** |
| 6 | P1 | `main.c` 音量路径 | 电位器读数直接作为逐样本增益，无平滑 → 抖动/拉链噪声 | **已修复**（一阶 IIR LPF） |
| 7 | 设计 | `GenDecayEnvelopeAsm` | 包络衰减启动绑在“波表位置到达 attack 区”，低音几乎不衰减，配合 round-robin 声部易堆积 | 未改（设计取舍） |
| 8 | 设计 | 双缓冲 | PDCA ping-pong 逻辑正确，但无 underrun 保护；主循环耗时过长会漏填 | 未改（健壮性） |
| 9 | 低 | `Player.c` | 乐谱指针无边界检查，异常数据可能越界读 Flash | 未改 |
| 10 | 低 | `AlgorithmTest.c` | 参考实现 `SynthC` 与 ASM 不等价（无插值、回绕条件不同），测试已陈旧 | 未改 |

---

## 3. 已应用修复详情

### 3.1 输出饱和（#1）

修复前（反汇编证据，`Debug/music-box-avr32.lss`）：

```
800021f0: e0 65 80 00   mov r5,32768     ; 错误上限
...
80002200: 16 b3         st.h r11++,r3    ; 0x8000 -> -32768
```

修复：`mov r5,32768` → `mov r5,32767`。修复后：

```
800021f2: e0 65 7f ff   mov r5,32767
```

下限 `mov r5,-32768` 保持不变（合法 int16）。

### 3.2 波表回绕差一（#2）

修复前：

```
    brhs wavePosUpdateEnd        ; 源码
800021c8: c0 42  brcc 800021d0      ; 汇编为无符号 >=
```

修复：`brhs` → `brhi`（严格大于才跳过回绕）。修复后：

```
    brhi wavePosUpdateEnd        ; 源码
800021c8: e0 8b 00 05  brhi 800021d2
```

### 3.3 PDCA/INTC 初始化顺序（#3）

`SSCInit()` 中移除了 `pdca_enable_interrupt_reload_counter_zero(0)` 与 `pdca_enable(0)`；
RCZ 中断与传输使能只在 `wp_start_ssc_tx()` 中进行（该函数在 `main()` 里 `INTC_register_interrupt()` 之后调用）。

### 3.4 构建清理与 const（#4）

- 从 `music-box-avr32.cproj` 删除 `AlgorithmTest.c` 的 `<Compile>` 项；Studio 依据 cproj 重生成 Makefile，构建日志不再编译它，map 中无 `AlgorithmTest` 引用。
- `EnvelopeTable.h`：`extern uint8_t` → `extern const uint8_t`（定义本就是 `const`）。实测 `EnvelopeTable` 位于 `.rodata.EnvelopeTable @ 0x80008a00`（Flash）。

> 注：移除 AlgorithmTest 后体积仅变化 16 字节，因为链接参数已带 `-Wl,--gc-sections` + `-fdata-sections`，其死代码/全局早已被回收；清除它仍是正确做法（不再编它、去除告警）。

### 3.5 ADC 采样时钟（#5）

ADC 公式：`f_ADC = f_PBA / (2*(PRESCAL+1))`，10-bit 上限 5 MHz。
原 `PRESCAL=1` → 48 MHz/4 = 12 MHz（超规格）。改为按 PBA 动态计算、目标 2 MHz：

```c
const uint32_t adc_target_hz = 2000000;
uint32_t prescal = (sysclk_get_pba_hz() + (2*adc_target_hz) - 1) / (2*adc_target_hz) - 1;
if (prescal > 0xFF) prescal = 0xFF;
AVR32_ADC.mr = (AVR32_ADC.mr & ~AVR32_ADC_MR_PRESCAL_MASK) | (prescal << AVR32_ADC_MR_PRESCAL_OFFSET);
```
48 MHz 时得到 `PRESCAL=11` → `f_ADC = 2 MHz`。采样保持 `SHTIM=0xF` 保持最大（适合 50k 电位器高阻源）。

### 3.6 音量 LPF（#6）

```c
#define ADC_LPF_SHIFT 4      /* 越大越平滑 */
static int16_t ReadADCSmoothed(uint16_t chn)
{
    static int32_t state_q8; static uint8_t primed;
    int32_t raw = ReadADC(chn);
    if (!primed) { state_q8 = raw << 8; primed = 1; return (int16_t)raw; }
    state_q8 += (((raw << 8) - state_q8) >> ADC_LPF_SHIFT);   /* Q8 一阶 IIR */
    return (int16_t)((state_q8 + (1 << 7)) >> 8);
}
```
主循环：`volume = ReadADCSmoothed(0);`

---

## 4. 变更文件清单

| 文件 | 变更 |
|------|------|
| `src/WaveTableSynthesizer/Synth_avr32.S` | 饱和上限 32767；回绕 `brhs`→`brhi` |
| `src/main.c` | SSCInit 去掉提前使能；ADC 预分频按 PBA 计算；新增 `ReadADCSmoothed()` 并用于音量 |
| `src/WaveTableSynthesizer/EnvelopeTable.h` | `extern const` |
| `music-box-avr32.cproj` | 移除 `AlgorithmTest.c` 编译项 |

---

## 5. 尚未处理的设计层问题（建议后续）

1. **包络触发**：`(waveTablePos>>8) >= waveTableAttackLen` 才推进包络，低音 attack 区极长 → 低音久不衰减；可考虑按样本时间/独立计数驱动包络。
2. **无 underrun 监测**：若 `SynthAsmFrame` 一帧耗时超过缓冲区周期（16 ms），会漏填导致卡顿。
3. **乐谱指针越界**：`PlayerProcess`/`PlayUpdateNextScoreTick` 应对 `Score[]` 做边界判断。
4. **参考测试陈旧**：`AlgorithmTest.c` 的 `SynthC` 与 ASM 不等价（无插值/回绕不同），如需回归测试需重写。
5. **音量线性映射**：低音量区 1 LSB 相对变化大；可选对数/平方映射。
