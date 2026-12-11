# Music Box · AVR32 波表音乐盒

AT32UC3B0512 上的**复音波表合成器**：内置钢琴/颤音等波表，按 SSCR 曲谱播放，经 I2S 输出到 MAX98357A；同时是一个 **USB 复合设备**（CDC 调试串口 + USB-MIDI + UAC1 麦克风采集预音量为单声道，采样率 32609 Hz）。

`AT32UC3B0512 · 48 MHz · 24 声部 · FreeRTOS · I2S 32.6 kHz · USB CDC+MIDI+UAC1 · MIT`

> 当前为 **v1**（8 MHz 晶振）。Rev2 硬件将换 19.2 MHz 晶振 → 精确 32000 Hz，见
> `docs/CLOCK_RESEARCH.md` §11。

---

## 系统概览

- **合成器（BankSynth）**：Flash 中的大端波表库，`SynthStep()` 每 8 样本步进一次，24 声部；热路径为手写 AVR32 汇编 `SynthRender_avr32.S`。
- **渲染路径**：`SynthStep` → 压缩器（可旁路）→ 音量 → DAC 半缓冲（立体声）；同一批样本作为**预音量混音**喂给 USB 麦克风与 LED VU。
- **RTOS**：FreeRTOS，音频任务优先级 4（最高），按键/LED 3，Player/控制 2；PDCA 半块中断唤醒音频任务。
- **输出**：SSC I2S 主机，PDCA 双缓冲（2×256 帧 = 8 ms/半块），TF 帧对齐启动。
- **输入/控制**：3 个用户按键（去抖 + 短按/长按）、电位器音量（ADC + IIR）、两路 PWM LED（INDICATOR VU / STATUS 状态）。
- **USB**：CDC + MIDI + UAC1 麦克风复合；麦克风声明 **32609 Hz**、1:1 不重采样、每帧 32/33 样本并用 PI 水位补偿吸收时钟漂移。

---

## 源码结构

```
music-box-avr32/
├─ music-box-avr32.atsln / .cproj        # Atmel Studio 工程（与 CMake 源列表同步）
├─ src/
│  ├─ app/      main.c, app_audio, app_pot, app_led, app_console, app_midi, app_ui, prof_timer.h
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

需要 Atmel AVR32 工具链 `avr32-gnu-toolchain 4.4.7` 与 `UC3B_DFP 1.0.29`（路径见 `CMakeLists.txt` 顶部）。

**Atmel Studio**：打开 `music-box-avr32.atsln`（`.cproj` 已更新到新目录结构）。

---

## 烧录

```powershell
$env:PYTHONPATH = "pyedbglib-fork;pymcuprog-fork"
& .venv\Scripts\python.exe -c "import sys;from pymcuprog.pymcuprog import main;sys.exit(main())" `
    write -t jtagice3 -d at32uc3b0512 -f build_cmake\music-box-avr32.hex --verify
& .venv\Scripts\python.exe -c "import sys;from pymcuprog.pymcuprog import main;sys.exit(main())" `
    reset -t jtagice3 -d at32uc3b0512
```

完整调试/断点/寄存器说明见 `docs/AVR32_FLASH_DEBUG.md`。

**注意**：改动 USB 音频描述符（采样率/包长）后，需在 Windows **删除/重插设备**让其重新枚举，否则端点不会更新。

---

## 运行诊断

调试 UART（1 Mbaud，`COMx`）每秒输出一行：

```
cpu=.. s=.. i=.. pk=.. cl=.. vol=.. v=.. u=.. fc=.. imax=.. fmax=..
ud=.. uu=.. up=.. ef=.. lv=.. en=.. sf=.. wr=..
```

其中 `s` 每 `SynthStep` 周期数、`i` 半块间隔、`pk/cl` DAC 峰值/削波、`v` 声部数、`ud/uu` USB 环形丢块/欠载、`lv` 水位、`sf/up` SOF/发包数、`wr` 实际写入样本数。`app_audio.c` 里 `DAC_TEST_DC` 可切成恒定 DC 做 DAC 通路隔离。

---

## 已知问题 / 路线

- **Rev1 时钟偏差**：8 MHz 晶振下 SSC 无法整数得到 32000（实际 ≈32609 Hz）。USB 麦克风声明 32609、1:1 不重采样，并用 32/33 + PI 吸收漂移；长录仍可能有极轻微欠载。**Rev2 换 19.2 MHz 晶振 → 精确 32000**（`docs/CLOCK_RESEARCH.md` §11）。
- **偷音咔哒**：并发声部超过 `POLY_NUM` 时轮询抢占仍在发声的声部会有台阶；系统性修复（交叉淡出）暂缓。

---

## 文档

| 文档 | 内容 |
|---|---|
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | 当前软件结构、FreeRTOS 任务、音频/USB 数据流、PDCA/SSC、诊断 |
| [docs/CLOCK_RESEARCH.md](docs/CLOCK_RESEARCH.md) | 时钟/I2S 采样率/PLL 约束、19.2 MHz Rev2 方案 |
| [docs/USB_AUDIO_MIDI_PC_RECORDING.md](docs/USB_AUDIO_MIDI_PC_RECORDING.md) | USB 复合设备描述符、32609 方案、实机验证 |
| [docs/SSC_I2S_NOTES.md](docs/SSC_I2S_NOTES.md) | SSC/I2S word period、PDCA 对齐、UC3B errata |
| [docs/AVR32_FLASH_DEBUG.md](docs/AVR32_FLASH_DEBUG.md) | 烧写与调试（pymcuprog fork） |
| [docs/AUDIT_FINDINGS.md](docs/AUDIT_FINDINGS.md) | 历次审计结论与修复记录 |

## License

[MIT](LICENSE)
