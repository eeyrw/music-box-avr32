# 架构说明（重构后）

> 器件：AT32UC3B0512（512 KB Flash / 96 KB SRAM），8 MHz 晶振，CPU/PBA 48 MHz。
> 本文描述**当前**的软件结构与数据流。相关专题见：
> `CLOCK_RESEARCH.md`（时钟/I2S/USB 采样率）、`SSC_I2S_NOTES.md`（SSC/word-period/errata）、
> `USB_AUDIO_MIDI_PC_RECORDING.md`（USB 复合设备）、`AUDIT_REPORT.md`（最初审计）。

---

## 1. 源文件结构（应用层）

| 文件 | 职责 |
|---|---|
| `src/main.c` | 仅做初始化 + 主循环调度；持有 `Player` 实例 |
| `src/app_audio.c/.h` | 音频引擎：SSC/PDCA 双缓冲、PDCA ISR、欠载恢复、每半块合成与 USB 供数、DAC 审计 |
| `src/app_pot.c/.h` | 电位器 ADC 采样 + 一阶 IIR 平滑 |
| `src/app_led.c/.h` | LED VU（PWM 亮度） |
| `src/app_console.c/.h` | CDC 调试控制台（命令 + 统计上报） |
| `src/app_midi.c/.h` | USB-MIDI 输入 → 合成器 `NoteOnAsm` |
| `src/WaveTableSynthesizer/` | 合成核心：`Player.c`（曲谱/时序）、`SynthCore.c`（C 参考）、`Synth_avr32.S`（实际使用的汇编）、`WaveTable.c`、`EnvelopeTable.c`、`score.c` |

所有 `app_*.c` 位于 `src/`，复用现有 include 路径；已在 `music-box-avr32.cproj` 的 `<Compile>` 中登记。

---

## 2. 音频数据流

```
Player32kProc / PlayerProcess (时序、包络、曲谱、NoteOn)
        │  (每半块推进一次)
        ▼
SynthAsmFrame(synth, half, AUDIO_BLOCK_HW)   ← Synth_avr32.S
        │
        ├─► DAC/I2S 缓冲 (half)：raw × volume/1024，钳位 int16  → PDCA → SSC → MAX98357A
        │
        └─► RawOutBuffer[]：raw 预音量混音，立体声交织 L=R
                 ├─► udi_audio_capture_write()  → USB 麦克风（下混为单声道，raw，与音量无关）
                 └─► 峰值 → LED VU
```

- 半块 `AUDIO_BLOCK_HW = 512` 个 16 位字（=256 立体声帧）。PDCA 在两个半块间交替。
- **音量只作用于 DAC/I2S**（在汇编里 `raw*volume>>10`）；录音与 LED 用 `raw`（预音量）。
- `RawOutBuffer` 由汇编 `Synth_avr32.S` 写入（符号名必须保持 `RawOutBuffer`），C 侧读取。
- `volume` 由 `mainSynthesizer.volume` 提供，主循环每轮用 `pot_read_filtered()` 更新。

### PDCA / SSC
- `app_audio.c` 中的 `pdca_int_handler`（`ISR()` 生成为文件内静态）只切换半块并置 `g_fill_request`。
- `audio_start()` 启动前轮询 TF 帧同步对齐，避免 L/R 随机翻转（AVR32788 §4.4.1）。
- `audio_recover_if_stalled()` 检测通道停止（欠载）后重对齐重启，避免抢占换声道。
- 主程序通过 `audio_register_interrupts()` 在 `INTC_init_interrupts()` 之后注册 PDCA 向量。

---

## 3. 音量 / LED

- 电位器：ADC 通道 0（PA03，`VOL_POT_1`），预分频按实际 PBA 计算（目标 f_ADC≈2 MHz）。
- 一阶 IIR 平滑（`POT_LPF_SHIFT=4`，Q8）→ `volume` (0..1023)。
- LED：`PWM_0`（PA07=INDICATOR，经 4.7k 串联、高电平点亮）。VU 用 raw 峰值，**CUPD 只写、读回为 0**，故平滑状态存 RAM。

---

## 4. USB（复合设备）

- 复合：CDC（调试串口）+ USB-MIDI（双向）+ UAC1 单声道麦克风（adaptive，无反馈）。
- 端点预算 6/6 用满（EP1 CDC-TX / EP2 CDC-RX / EP3 CDC-notify / EP4 MIDI-IN / EP5 MIDI-OUT / EP6 Audio-iso-IN）。
- 三个功能各带 IAD（Windows 复合要求）。
- 详见 `USB_AUDIO_MIDI_PC_RECORDING.md`（含描述符审计与实机验证）。

---

## 5. CDC 调试命令

串口 115200 8N1（设备会枚举成一个 COM 口）。

| 命令 | 作用 |
|---|---|
| `C` | 上报一次窗口统计并清零：`CPU=... fillAvg/fillMax`（每半块合成耗时）、`intAvg/intMax`（半块播放周期）、`und`（欠载数）、`I2S max/clip/mute/voices` |
| `S` / `X` | 开始/停止回传电位器读数：每行 `raw,volume` |
| `M` | 切换 DAC 静音（数据置零、SSC 时钟照跑，用于隔离排查） |
| 其它字符 | 原样回显（验证 CDC 收发） |

---

## 6. 构建 / 烧录（命令行）

- 构建（Atmel Studio 无头）：`AtmelStudio.exe <sln> /build Debug /project music-box-avr32 /out <log>`（`/rebuild` 为全量）。
- 烧录/调试（AT32 用 `atprogram`，非 `avr32program`）：
  ```
  atprogram -t jtagice3 -i JTAG -d at32uc3b0512 program -e --verify -f Debug/music-box-avr32.elf
  atprogram -t jtagice3 -i JTAG -d at32uc3b0512 reset
  ```

---

## 7. 已知问题 / 待办

1. **偷音咔哒（暂缓，后续系统性设计）**：曲谱并发声部 > `POLY_NUM`，轮询 `NoteOnAsm` 抢占仍在响的声部 → 每次相位复位产生台阶 → 约每 0.243 s（乐谱音符间隔）一次咔哒。已实测证实：低复音（MIDI 弹几个音）无咔哒；`POLY_NUM` 提到 24 仍饱和；48 MHz 下填充约 92% CPU。根治需“无咔哒抢占（交叉淡出）”或更多复音/优化。
2. **时钟 32k 失配**：8 MHz 下 I2S≈32608.7 Hz，USB 声明 32000 Hz，生产快于消费 ~1.9% → 录音会有缓慢速率/丢补。换 19.2 MHz 可精确 32.000 kHz（见 `CLOCK_RESEARCH.md`）。
3. **主频上限**：8 MHz 晶振下整数 PLL 最高到 **56 MHz**（60 MHz 受 VCO 80–240 MHz 约束凑不出）。
4. **硬件**：LED 串联 4.7k 偏暗（可改 ~330Ω–1k）；电位器无 RC（可加 10k+100nF）；ADVREF 去耦见数据手册。
