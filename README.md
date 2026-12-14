# Music Box · AVR32 波表音乐盒

AT32UC3B0512 上的**复音波表合成器**：内置合成 MusicBox ~58k 波表（v8，58340 B），按 SSCR 曲谱播放，经 I2S 输出到 MAX98357A；同时是一个 **USB 复合设备**（CDC 下载口 + USB-MIDI + UAC1 麦克风采集压缩后、预音量的信号为单声道，采样率 32000 Hz）。

`AT32UC3B0512 · 51.2 MHz · 24 声部 · FreeRTOS · I2S 32.0 kHz · USB CDC+MIDI+UAC1 · MIT`

> 当前硬件为 **Rev2（19.2 MHz 晶振）**：PLL0 = 51.2 MHz → SSC 精确 32000 Hz，
> PLL1 = 48 MHz → USB 精确全速。8 MHz 的 Rev1 方案已不再使用，见
> `docs/CLOCK_RESEARCH.md` §7/§11。

---

## 系统概览

- **合成器（BankSynth）**：Flash 中的大端波表库，`SynthStep()` 每 8 样本步进一次，24 声部；热路径为手写 AVR32 汇编 `SynthRender_avr32.S`。
- **渲染路径**：`SynthStep` → 压缩器（可旁路）→ 音量 → DAC 半缓冲（立体声）；压缩后、预音量的信号喂给 USB 麦克风；LED VU 取压缩前峰值。
- **RTOS**：FreeRTOS，音频任务优先级 4（最高），按键/LED 3，Player/控制 2，CDC 下载 1；PDCA 半块中断唤醒音频任务。
- **输出**：SSC I2S 主机，PDCA 双缓冲（2×256 帧 = 8 ms/半块），TF 帧对齐启动。
- **输入/控制**：3 个用户按键（去抖 + 短按/长按）、电位器音量（ADC + IIR）、两路 PWM LED（INDICATOR VU / STATUS 状态）。
- **USB**：CDC 下载口 + MIDI + UAC1 麦克风复合；麦克风声明 **32000 Hz**、**Asynchronous 等时 IN**（`bmAttributes=0x05`，无反馈端点），`wMaxPacketSize=66`。I2S 与 USB SOF 独立，packetizer 每帧按环形缓冲水位发送 31/32/33 个样本（正常 32），由主机适应设备时钟。

---

## 源码结构

```
music-box-avr32/
├─ music-box-avr32.atsln / .cproj        # Atmel Studio 工程（与 CMake 源列表同步）
├─ src/
│  ├─ app/      main.c, app_audio, app_pot, app_led, app_download, app_fault, app_midi, app_ui, prof_timer.h
│  ├─ synth/    SynthCore, SynthRender_avr32.S, SynthConfig.h, SynthTables.h, WaveTableBank.h,
│  │            compressor, audio_gain, synth_bench
│  ├─ score/    Player (曲谱/时序/RTOS 任务), sscr_player.c (SSCR 解析), sspl_data, sspl_player
│  ├─ storage/  BankFlash, bank_be (大端波表库镜像), spi_flash
│  ├─ Config/   conf_board/clock/sleepmgr/usb, FreeRTOSConfig.h
│  ├─ ASF/      AT32UC3B 外设驱动（gpio/ssc/pdca/usbb/…）
│  ├─ FreeRTOS/ 内核 + GCC_AVR32_UC3 端口
│  ├─ asf.h
│  └─ user_board.h
├─ CMakeLists.txt                        # 主构建（已验证）
├─ docs/                                 # 架构/时钟/USB/审计等专题
└─ tools/                                # 波表/曲谱转换、音频诊断
```

---

## 构建（CMake，主路径）

```powershell
$cmake = 'D:\CMake\bin\cmake.exe'
& $cmake -S . -B build_cmake -G Ninja
& $cmake --build build_cmake          # 产物 build_cmake/music-box-avr32.elf/.hex
```

只需要 Atmel AVR32 工具链 `avr32-gnu-toolchain 4.4.7`。UC3B 设备头文件（DFP 1.0.29）
已裁剪并内置到 `music-box-avr32/src/DFP/AT32UC3B0512/`，不再依赖 Atmel Studio 的
外部 `UC3B_DFP` pack；`CMakeLists.txt` 默认指向该本地副本。

Linux/WSL 构建：

```bash
cmake -S . -B build_linux_cmake -G Ninja
cmake --build build_linux_cmake
```

**Atmel Studio**：打开 `music-box-avr32.atsln`（`.cproj` 已更新到新目录结构）。

---

## 烧录

两种模式，区别是**是否写入 `.bank` 区**：

```bash
# 应用更新：只写 app，保留 CDC 上传的 WaveTableBank 和 metadata
.venv-linux/bin/python tools/flash_fw.py --mode app

# 全量/出厂：app + 编译进去的 bank（会覆盖 CDC 上传的音色）
.venv-linux/bin/python tools/flash_fw.py --mode full
```

底层对应 `build_linux_cmake/music-box-avr32-app.hex`（已排除 `.bank`）和
`music-box-avr32.hex`（完整镜像）。手工命令：

```powershell
$env:PYTHONPATH = "pyedbglib-fork;pymcuprog-fork"
& .venv\Scripts\python.exe -c "import sys;from pymcuprog.pymcuprog import main;sys.exit(main())" `
    write -t jtagice3 -d at32uc3b0512 -f build_cmake\music-box-avr32-app.hex --verify
```

完整调试/断点/寄存器说明见 `docs/AVR32_FLASH_DEBUG.md`。

**注意**：改动 USB 音频描述符（采样率/包长）后，需在 Windows **删除/重插设备**让其重新枚举，否则端点不会更新。

---

## 运行诊断

调试 UART（1 Mbaud，`COMx`）每秒输出一行：

```
cpu=.. s=.. i=.. pk=.. cl=.. vol=.. v=.. u=.. fc=.. imax=.. fmax=..
ud=.. uu=.. up=.. ef=.. lv=.. en=.. sf=.. wr=.. heap=.. hwa=.. hwp=.. hwc=.. hwd=.. hwb=.. hwl=..
```

其中 `s` 每 `SynthStep` 周期数、`i` 半块间隔、`pk/cl` DAC 峰值/削波、`v` 声部数、`ud/uu` USB 环形丢块/欠载、`lv` 水位、`sf/up` SOF/发包数、`wr` 实际写入样本数；`heap` 是剩余 FreeRTOS heap，`hwa/hwp/hwc/hwd/hwb/hwl` 分别是 audio/player/control/download/button/led 任务的最小剩余栈（words）。`app_audio.c` 里 `DAC_TEST_DC` 可切成恒定 DC 做 DAC 通路隔离。

CDC 现在不再输出调试信息，而是 **WaveTableBank / SSPL 下载口**（PIC32 兼容协议）。
调试信息只走上面的物理 UART。CDC 协议：

```text
I                     -> INFO size=<SPI bytes> count=<scores>
X <len> <crc32>       -> 烧写内部 WaveTableBank（R + payload -> OK）
W <addr> <len> <crc32>-> 烧写外部 SPI Flash 曲谱库（预留）
K                     -> bank state=<0|1|2> len=<bytes>
F                     -> 注入测试故障（UART FAULT -> WDT 复位 -> PREV FAULT）
A                     -> panic：停止播放并关闭所有 voice
```

主机脚本：`tools/upload_bank.py`、`tools/upload_sspl.py`、`tools/panic.py`；
播放 MIDI 可用 `tools/play_midi.sh file.mid`（退出/中断时自动 panic）。详见
`docs/BANK_DOWNLOAD_PROTOCOL.md`。

---

## 已知问题 / 路线

- **时钟**：Rev2 使用 19.2 MHz 晶振，PLL0 8/3 = 51.2 MHz、SSC DIV=25 → 精确 32000 Hz；PLL1 5/2 = 48 MHz → USB。UAC1 采用 Asynchronous IN，packetizer 的 31/32/33 样本帧只用于吸收主机 SOF 与 I2S 的 ppm 级漂移，正常情况下以 32 样本/帧为主。
- **偷音咔哒**：并发声部超过 `POLY_NUM` 时轮询抢占仍在发声的声部会有台阶；系统性修复（交叉淡出）暂缓。
- **故障处理**：断言/栈溢出/heap 失败锁存到 SRAM `0x16F00`，UART 报告后 WDT 复位；下次启动打印 `PREV FAULT`。外部 SPI 曲谱库芯片未焊接，`W` 上传待装板后实测。

---

## 文档

| 文档 | 内容 |
|---|---|
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | 当前软件结构、FreeRTOS 任务、音频/USB 数据流、PDCA/SSC、诊断 |
| [docs/CLOCK_RESEARCH.md](docs/CLOCK_RESEARCH.md) | 时钟/I2S 采样率/PLL 约束、19.2 MHz Rev2 方案 |
| [docs/USB_AUDIO_MIDI_PC_RECORDING.md](docs/USB_AUDIO_MIDI_PC_RECORDING.md) | USB 复合设备描述符、32000 Hz 异步采集、实机验证 |
| [docs/SSC_I2S_NOTES.md](docs/SSC_I2S_NOTES.md) | SSC/I2S word period、PDCA 对齐、UC3B errata |
| [docs/AVR32_FLASH_DEBUG.md](docs/AVR32_FLASH_DEBUG.md) | 烧写与调试（pymcuprog fork、GDB server） |
| [docs/BANK_DOWNLOAD_PROTOCOL.md](docs/BANK_DOWNLOAD_PROTOCOL.md) | CDC 下载协议（`X` bank / `W` SSPL）与 SPI Flash 接线 |
| [docs/FREERTOS_PORT_AVR32.md](docs/FREERTOS_PORT_AVR32.md) | FreeRTOS AVR32 移植笔记（AVR32A 栈帧、tick、GDB 验证、AVR32 独有坑） |
| [docs/RTOS_USAGE_AUDIT.md](docs/RTOS_USAGE_AUDIT.md) | FreeRTOS 使用审计（任务/队列/ISR、heap、跨任务竞争、改进优先级） |
| [docs/experiments/clock_drift_30min/README.md](docs/experiments/clock_drift_30min/README.md) | 30 分钟 USB 时钟漂移实验（报告 + CSV + 原始日志） |
| [docs/UAC_Review.md](docs/UAC_Review.md) | USB Audio 描述符与 Audio Streaming 审计 |
| [docs/AUDIT_FINDINGS.md](docs/AUDIT_FINDINGS.md) | 历次审计结论与修复记录 |

## License

[MIT](LICENSE)
