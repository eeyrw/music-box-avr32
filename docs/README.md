# 文档索引

AT32UC3B0512 波表音乐盒 —— 项目文档。

| 文档 | 内容 |
|---|---|
| [ARCHITECTURE.md](ARCHITECTURE.md) | **当前软件结构**：模块划分、音频数据流、USB/CDC、构建烧录、已知问题 |
| [CHANGELOG.md](CHANGELOG.md) | 本轮变更记录（Bug 修复 / 功能 / 重构 / 诊断结论） |
| [AUDIT_REPORT.md](AUDIT_REPORT.md) | 最初的代码审计与修复（合成器/ADC/中断等） |
| [CLOCK_RESEARCH.md](CLOCK_RESEARCH.md) | 时钟研究：I2S(SSC) 采样率 + USB 48 MHz、PLL 约束、晶振选型、19.2 MHz 方案 |
| [SSC_I2S_NOTES.md](SSC_I2S_NOTES.md) | SSC/I2S：word period、PDCA 通道对齐、UC3B errata |
| [USB_AUDIO_MIDI_PC_RECORDING.md](USB_AUDIO_MIDI_PC_RECORDING.md) | USB 复合设备（CDC+MIDI+UAC1 麦克风）：描述符审计、实机验证、PC 直录 |
| [AVR32_FLASH_DEBUG.md](AVR32_FLASH_DEBUG.md) | **AVR32 烧写与调试**：pymcuprog fork、user page、fuses、OCD 断点、协议要点、审计结果 |

## 快速状态（截至本次整理）
- 主频 48 MHz（8 MHz 晶振，PLL0 ×6）；复音 `POLY_NUM=24`。
- 音频：`und=0`，无削波；USB 录音/播放、MIDI 收发、CDC 串口均实机验证可用。
- 已知待办：**偷音咔哒**（曲谱并发超过复音，暂缓系统性解决）；**8 MHz 下 I2S≈32.4k 与 USB 32k 失配**（换 19.2 MHz 根治）。
