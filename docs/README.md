# 文档索引

AT32UC3B0512 复音波表音乐盒（v1）—— 项目文档。

| 文档 | 内容 |
|---|---|
| [ARCHITECTURE.md](ARCHITECTURE.md) | **当前软件结构**：`app/synth/score/storage` 模块、FreeRTOS 任务、音频/USB 数据流、PDCA/SSC、诊断 |
| [CLOCK_RESEARCH.md](CLOCK_RESEARCH.md) | 时钟/I2S 采样率/PLL 约束、19.2 MHz Rev2 方案（§11） |
| [USB_AUDIO_MIDI_PC_RECORDING.md](USB_AUDIO_MIDI_PC_RECORDING.md) | USB 复合设备描述符、32609 方案与实机验证 |
| [SSC_I2S_NOTES.md](SSC_I2S_NOTES.md) | SSC/I2S word period、PDCA 对齐、UC3B errata |
| [AVR32_FLASH_DEBUG.md](AVR32_FLASH_DEBUG.md) | AVR32 烧写与调试（pymcuprog fork、断点、fuses、GDB server） |
| [AUDIT_FINDINGS.md](AUDIT_FINDINGS.md) | 历次审计结论与修复记录 |
| [CHANGELOG.md](CHANGELOG.md) | 变更记录 |

## 快速状态（v1）

- 主频 48 MHz（8 MHz 晶振），24 声部，FreeRTOS；上电静音，USB-MIDI/按键触发发声。
- 音频：SSC/I2S + PDCA 双缓冲，`und=0`；压缩器 int64 修复、可旁路。
- USB：CDC + MIDI（RX 环形缓冲）+ UAC1 麦克风，麦克风声明 32609 Hz、1:1 + 32/33 PI 补偿。
- 待办/后续：Rev2 换 19.2 MHz 晶振 → 精确 32000（去重采样/补偿）；偷音咔哒（交叉淡出）。
