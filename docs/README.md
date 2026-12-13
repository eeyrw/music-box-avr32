# 文档索引

AT32UC3B0512 复音波表音乐盒（Rev2）—— 项目文档。

| 文档 | 内容 |
|---|---|
| [ARCHITECTURE.md](ARCHITECTURE.md) | **当前软件结构**：`app/synth/score/storage` 模块、FreeRTOS 任务、音频/USB 数据流、PDCA/SSC、诊断 |
| [CLOCK_RESEARCH.md](CLOCK_RESEARCH.md) | 时钟/I2S 采样率/PLL 约束、19.2 MHz Rev2 配置（§10–§11） |
| [USB_AUDIO_MIDI_PC_RECORDING.md](USB_AUDIO_MIDI_PC_RECORDING.md) | USB 复合设备描述符、32000 Hz Asynchronous 采集、实机验证 |
| [UAC_Review.md](UAC_Review.md) | USB Audio 描述符与 Audio Streaming 审计/修改建议 |
| [FREERTOS_PORT_AVR32.md](FREERTOS_PORT_AVR32.md) | **FreeRTOS AVR32 移植笔记**：AVR32A 栈帧、tick、51.2 MHz、GDB 验证、AVR32 独有坑 |
| [RTOS_USAGE_AUDIT.md](RTOS_USAGE_AUDIT.md) | **FreeRTOS 使用审计**：任务/队列/ISR、heap 1.1 KB、Player 跨任务竞争、下载任务建议 |
| [experiments/clock_drift_30min/README.md](experiments/clock_drift_30min/README.md) | **30 分钟 USB 时钟漂移实验**：报告、CSV、原始日志（+1/-1 样本、ppm、环形水位） |
| [FLASH_LAYOUT_NOTES.md](FLASH_LAYOUT_NOTES.md) | **Flash 分区与内部 FLASHC 烧写**：96 KB app + 416 KB bank 区、`.bank` 固定地址、自测 |
| [BANK_DOWNLOAD_PROTOCOL.md](BANK_DOWNLOAD_PROTOCOL.md) | **CDC 下载协议**：`X` bank / `W` SSPL、CRC32、metadata、SPI Flash 接线 |
| [SSC_I2S_NOTES.md](SSC_I2S_NOTES.md) | SSC/I2S word period、PDCA 对齐、UC3B errata |
| [AVR32_FLASH_DEBUG.md](AVR32_FLASH_DEBUG.md) | AVR32 烧写与调试（pymcuprog fork、断点、fuses、GDB server） |
| [AUDIT_FINDINGS.md](AUDIT_FINDINGS.md) | 历次审计结论与修复记录（含 Round-5/6 USB 与 FreeRTOS） |
| [CHANGELOG.md](CHANGELOG.md) | 变更记录 |

## 快速状态（Rev2）

- 主频 51.2 MHz（19.2 MHz 晶振，PLL0 8/3），24 声部，FreeRTOS；上电静音，USB-MIDI/按键触发发声。
- 音频：SSC/I2S + PDCA 双缓冲，`und=0`；压缩器 int64 修复、可旁路；I2S 精确 32000 Hz。
- USB：CDC 下载口 + MIDI（RX 环形缓冲）+ UAC1 麦克风；CDC 不再输出调试信息。UAC1 为 **Asynchronous IN**、`tSamFreq=32000`、`wMaxPacketSize=66`，每帧按水位发 31/32/33 样本。
- FreeRTOS tick：`COMPARE=51200`，51.2 MHz 下精确 1 kHz（修复了残留的 48 MHz 宏）。
- Flash：96 KB app + 416 KB bank 区；metadata 在 `0x80018000`、body 在 `0x80018200`；CDC `X` 上传 bank 已验证。
- 待办/后续：偷音咔哒（交叉淡出）；堆只剩 ~1.2 KB；外部 SPI Flash 曲谱库焊接后启用 `W`。
