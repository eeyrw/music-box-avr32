# Music Box · AVR32 波表音乐盒

在 AVR32 UC3B 上实现的**复音波表合成器**：播放钢琴波表曲谱，经 I2S 输出到 MAX98357A 功放；同时作为 **USB 复合设备**（CDC 调试串口 + USB-MIDI 输入 + UAC1 麦克风采集预音量混音）。合成器热路径是一段手写 AVR32 汇编，并做过声部外层（voice-outer）重构。

`AT32UC3B0512` · `48 MHz` · `24 声部` · `I2S 32 kHz` · `USB CDC + MIDI + UAC1` · `MIT`

---

## 系统框图

![系统框图](docs/system-architecture.svg)

> 框图源文件：`docs/architecture.d2`（D2 图即代码），重新生成：
> `d2 --pad 10 docs/architecture.d2 docs/system-architecture.svg`。数据流概要：
>
> `Player`（曲谱/时序）→ `SynthAsmFrame`（24 声部波表合成，读 Flash 中的 `WaveTable`/`EnvelopeTable`）
> → 一路写 `RawOutBuffer`（预音量混音，L=R）→ USB 麦克风 / LED VU；
> → 另一路经 `Mix/Gain`（归一化、固定预增益、饱和、音量）→ `SSC/I2S + PDCA 双缓冲` → `MAX98357A` → 扬声器。

---

## 主要特性

- **24 声部波表合成**：线性插值、256 级衰减包络、`mac` 混音、双段饱和；热路径为手写 AVR32 汇编。
- **声部外层调度**（voice-outer）：每声部的波表地址/长度/增量/包络每块只取一次，逐帧累加到 int32 缓冲后再统一归一化/增益/削波——相比采样外层**填充耗时降低约 29%**。
- **I2S 音频输出**：SSC 主机模式，32 kHz / 16-bit 立体声，PDCA 双缓冲（2×256 帧 = 8 ms/半块），含欠载检测与帧对齐恢复。
- **USB 复合设备**：CDC 调试控制台（115200）、USB-MIDI 音符输入、UAC1 单声道麦克风（采集**预音量**混音，与音量旋钮无关）。
- **控制与指示**：ADC 电位器音量（一阶 IIR 平滑）、PWM LED VU（raw 峰值亮度）。
- **内置实时遥测**：CPU 周期计数器统计每半块合成耗时、播放周期、欠载数、DAC 峰值/削波、活动声部数，经 CDC 命令 `C` 读取。

---

## 性能

在同一段 24 声部满负荷乐句、同一 15 s 窗口、48 MHz 下实测（固件自带 `AVR32_COUNT` 周期计数）：

| 版本 | fillAvg（周期/半块） | fillMax（最坏） | CPU 占用 |
|---|---:|---:|---:|
| 采样外层（原始） | ≈ 339,100 | ≈ 345,400 | ≈ 90% |
| **声部外层（当前）** | **≈ 240,600** | **≈ 246,000** | **≈ 64%** |

- 平均耗时 **−29%（≈1.41×）**，最坏耗时 ↓28.8%；每半块省下约 **98,500 周期 ≈ 2.05 ms**（8 ms 的块）。
- 播放周期 `intAvg ≈ 376,832` 周期（≈8 ms），运行 `und=0`（无欠载）。

---

## 硬件

| 项目 | 说明 |
|---|---|
| MCU | AT32UC3B0512（AVR32 UC3B，512 KB Flash / 96 KB SRAM） |
| 时钟 | 8 MHz 晶振 → PLL0 = 48 MHz（CPU/PBA），PLL1 = 48 MHz（USB） |
| 音频输出 | SSC + PDCA → I2S → MAX98357A（Class-D），`SD` 使能引脚 PB04 |
| 音量 | ADC 通道 0（PA03 电位器），一阶 IIR 平滑 → `volume` 0..1023 |
| 指示 | PWM_0（PA07）驱动指示 LED，亮度随 raw 峰值 |
| USB | 全速复合设备，VID `0x03EB` / PID `0x2423`，产品名 "AVR32 WaveTable Synth" |

---

## 构建

**Atmel Studio 7**：打开 `music-box-avr32.atsln`，选 `Debug`/`Release` 直接 Build。
依赖：`avr32-gnu-toolchain 4.4.7`、Device Pack `UC3B_DFP 1.0.29`。

**命令行**（GNU make，需把 Atmel 的 `shellutils` 与 toolchain `bin` 加入 PATH）：

```powershell
$env:PATH = "D:\Atmel\Studio\7.0\shellutils;D:\Atmel\Studio\7.0\toolchain\avr32\avr32-gnu-toolchain\bin;" + $env:PATH
cd music-box-avr32\Debug
make all -j4          # 注意默认目标是第一个 .o，需显式 all
```

产物：`Debug/music-box-avr32.elf/.hex/.srec/.lss/.map`。

---

## 烧录 / 调试

官方工具 `atprogram`（AT32 系列，非 `avr32program`）：

```powershell
atprogram -t jtagice3 -i jtag -d AT32UC3B0512 program -f music-box-avr32.hex
atprogram -t jtagice3 -i jtag -d AT32UC3B0512 reset
```

本仓库同时包含 `pymcuprog`/`pyedbglib` fork 的 AVR32 实现，可直接烧写、读写 user page、读 fuses，并提供在线调试 CLI（halt/run/step、寄存器、系统寄存器、6 个 PC 断点、2 个数据断点）：

```powershell
$env:PYTHONPATH = "pyedbglib-fork;pymcuprog-fork"
$py = ".venv\Scripts\python.exe"

& $py -c "import sys; from pymcuprog.pymcuprog import main; sys.exit(main())" `
    write -t jtagice3 -d at32uc3b0512 -f build_cmake\music-box-avr32.hex --verify

& $py -m pymcuprog.avr32debug -e "halt; bp set 0x800072c0; continue 3; regs; run"
```

完整说明（工具用法、协议/OCD 寄存器、断点、user page/fuses、审计结果与注意事项）见
[`docs/AVR32_FLASH_DEBUG.md`](docs/AVR32_FLASH_DEBUG.md)。

---

## CDC 调试命令

设备枚举为一个 COM 口（115200 8N1）：

| 命令 | 作用 |
|---|---|
| `C` | 上报一次窗口统计并清零：`fillAvg/fillMax`（合成耗时）、`intAvg/intMax`（播放周期）、`und`（欠载）、`I2S max/clip/mute/voices` |
| `S` / `X` | 开始 / 停止回传 `raw,volume` |
| `M` | 切换 DAC 静音（数据置零、SSC 时钟照跑，用于隔离排查） |
| 其它 | 原样回显 |

---

## 仓库结构

```
music-box-avr32/
├─ music-box-avr32.atsln / .cproj      # Atmel Studio 工程
├─ src/
│  ├─ main.c                            # 初始化 + 主循环调度
│  ├─ app_audio.c/.h                    # SSC/PDCA 双缓冲、PDCA ISR、合成填充、USB 供数
│  ├─ app_pot.c/.h                      # 电位器 ADC + IIR
│  ├─ app_led.c/.h                      # LED VU (PWM)
│  ├─ app_console.c/.h                  # CDC 调试控制台
│  ├─ app_midi.c/.h                     # USB-MIDI → NoteOnAsm
│  ├─ Config/                           # 时钟/USB/板级配置
│  └─ WaveTableSynthesizer/
│     ├─ Synth_avr32.S                  # 手写汇编合成器（热路径）
│     ├─ SynthCore.c/.h                 # 结构体 + C 参考实现
│     ├─ Player.c/.h                    # 曲谱/时序/包络驱动
│     ├─ WaveTable.c/.h                 # 钢琴波表 + 音高增量表
│     ├─ EnvelopeTable.c/.h             # 衰减包络表
│     ├─ score.c                        # 曲谱数据
│     └─ AlgorithmTest.c                # 主机侧参考测试（不参与固件构建）
└─ docs/                                # 架构、时钟、USB、审计等专题文档
```

---

## 文档

| 文档 | 内容 |
|---|---|
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | 软件结构、音频数据流、USB/CDC、构建烧录、已知问题 |
| [docs/USB_AUDIO_MIDI_PC_RECORDING.md](docs/USB_AUDIO_MIDI_PC_RECORDING.md) | USB 复合设备描述符审计与实机验证 |
| [docs/CLOCK_RESEARCH.md](docs/CLOCK_RESEARCH.md) | 时钟 / I2S 采样率 / PLL 约束 |
| [docs/SSC_I2S_NOTES.md](docs/SSC_I2S_NOTES.md) | SSC/I2S word period、PDCA 对齐、errata |
| [docs/AUDIT_REPORT.md](docs/AUDIT_REPORT.md) | 代码审计与修复记录 |
| [docs/CHANGELOG.md](docs/CHANGELOG.md) | 变更记录 |

---

## 已知问题

- **偷音咔哒**：密集曲谱并发声部超过 `POLY_NUM` 时轮询抢占仍在发声的声部产生台阶；系统性修复（交叉淡出 / 更多复音）暂缓。
- **8 MHz 下 I2S≈32.4k 与 USB 32k 轻微失配**：换 19.2 MHz 晶振可精确 32.000 kHz（见 `CLOCK_RESEARCH.md`）。

---

## License

[MIT](LICENSE) © 2023 Yuan
