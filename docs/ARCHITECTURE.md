# 架构说明

> 器件：AT32UC3B0512（512 KB Flash / 96 KB SRAM），19.2 MHz 晶振，CPU/PBA 51.2 MHz，FreeRTOS。
> 本文描述**当前 v1**的结构。专题见 `CLOCK_RESEARCH.md`、`SSC_I2S_NOTES.md`、`USB_AUDIO_MIDI_PC_RECORDING.md`、`AVR32_FLASH_DEBUG.md`。

---

## 1. 源码结构

```
src/
├─ app/      main.c（初始化+任务创建）、app_audio（SSC/PDCA、音频任务、profiler）、
│            app_pot（ADC+IIR）、app_led（PWM 初始化）、app_download（CDC 下载协议）、
│            app_midi（USB-MIDI→音符队列）、app_ui（按键+双 LED）、app_fault（故障锁存/WDT 复位）、
│            prof_timer.h（TC2 profiler）
├─ synth/    SynthCore（合成器/发声单元/包络/滤波/声部分配）、SynthRender_avr32.S（热路径）、
│            SynthConfig.h、SynthTables.h、WaveTableBank.h、compressor（压缩器）、
│            audio_gain（dB→Q15 增益）、synth_bench（可选启动 bench）
├─ score/    Player（曲谱时序 + PlayerTask + 音符事件队列）、sscr_player.c（SSCR 解析，被 Player.c #include）、
│            sspl_data（内嵌曲谱容器）、sspl_player.h
├─ storage/  BankFlash（Flash 读）、bank_be（大端波表库镜像）、spi_flash
├─ Config/   conf_board/clock/sleepmgr/usb、FreeRTOSConfig.h
├─ ASF/      UC3B 外设驱动
├─ FreeRTOS/ 内核 + GCC_AVR32_UC3 端口
└─ asf.h, user_board.h
```

## 2. FreeRTOS 任务

| 任务 | 优先级 | 职责 |
|---|---:|---|
| `audio_task` | 4 | 等待 PDCA 半块通知，渲染一块（合成+压缩+音量），写 DAC 半缓冲与 USB 环形；统计 profiler |
| `app_ui_button_task` | 3 | 5 ms 采样 3 键，去抖/短按/长按 → 按键事件队列 |
| `led_task` | 3 | 2 ms 更新 INDICATOR VU / STATUS 状态灯 |
| `PlayerTask` | 2 | 消费按键事件 + 1 ms 推进曲谱时序 → 音符事件队列 |
| `control_task` | 2 | `midi_service()`、电位器采样、1 s P 行 |
| `download_task` | 1 | CDC 下载协议、bank 擦写、SPI 曲谱上传（384 words） |

- 音频最高优先级；LED/按键低于音频，避免抢占渲染。
- **上电默认不播放曲谱**（`main.c` 不再调用 `PlayerPlay()`），设备静音启动，仅响应 USB-MIDI 与按键。KEY1 可手动起播曲谱。
- 致命故障（断言/栈溢出/heap 失败）锁存到 SRAM `0x16F00`，UART 打印后 WDT 复位；下次启动打印 `PREV FAULT`。

## 3. 音频数据流

```
SynthStep()（每 8 样本）       ← synth/SynthRender_avr32.S
  → 预压缩 int32 混音 s_synth[]
  → compressor（可 COMP_BYPASS）→ comp（压缩后、预音量）
  → 音量 Q15 → DAC 半缓冲 half[]（立体声 L=R）→ PDCA → SSC(I2S) → MAX98357A
  → comp → RawOutBuffer[]（立体声交织 L=R）→ udi_audio_capture_write()
           （L/R 下混单声道）→ USB 麦克风
  → s_synth 压缩前峰值 → LED VU
```

- 半块 `AUDIO_BLOCK_HW=512` 个 16 位字（256 立体声帧 = 8 ms）。音频任务每次渲染一整块（256 单声道样本）。
- 压缩器与音量：`compressor.c`（int64 乘法，`COMP_BYPASS` 时固定 `>>1`）；`volume_gain_q15` 二次 dB 曲线（0..1023 → 0..-60 dB）。
- **PDCA 双缓冲**：`audio_init` 配置通道；`audio_start` 先在 TF 帧同步边沿对齐再 `pdca_enable`（避免 L/R 随机翻转，AVR32788 §4.4.1）；`pdca_int_handler` 每次半块切换 `g_active_half` 并 `pdca_reload_channel` 另一半，通知音频任务。
- **SSC**：`ssc_i2s_init(&SSC, 32000, 16, 16, SSC_I2S_MODE_STEREO_OUT, PBA)` —— `frame_bit==data_bit==16` 时驱动内部为 32 位时钟/帧、WS 50%，**不要改**（见 `SSC_I2S_NOTES.md`）。Rev2 19.2 MHz 下 Fs=32000.000 Hz。

## 4. USB（复合设备）

- **CDC 下载口** + USB-MIDI（双向 bulk）+ UAC1 单声道麦克风（等时 IN），各带 IAD。CDC 不再输出调试信息；调试走物理 UART。
- 麦克风：Asynchronous IN，描述符声明 **32000 Hz**、`wMaxPacketSize 66`；每 SOF 发 31/32/33 个样本（正常 32），预提交避免 IN token 无数据。
- MIDI：`udi_midi` RX 用 **512 B 环形缓冲**（单包到达间隔<1 ms 也不丢 NoteOff）；`app_midi` 解析 4 字节事件包，`xQueueSend` 允许短暂阻塞，避免队列满丢 NoteOff。CC120/CC123 与 System Reset 触发 panic；CDC `A` 提供不依赖 MIDI 端口的全关路径。
- 改动描述符后需在 Windows **删除/重插设备**重新枚举。

## 5. 诊断

调试 UART（1 Mbaud）每秒一行（字段见 `README.md`，含各任务 `hwa/hwp/hwc/hwd/hwb/hwl`）。关键技术点：
- **PCCNT 在 UC3B 不可用**（数据手册标注 Unused）；profiler 改用 **TC 通道 2**（`TIMER_CLOCK3=MCK/8=6 MHz` 自由运行），`PROF_TC_SCALE=8`，不占用 RTOS 的 COUNT/COMPARE。
- `DAC_TEST_DC`（`app_audio.c`）可输出恒定 DC，用于隔离 DAC/PDCA/功放通路。
- fault 锁存/回放与 CDC `F` 自检命令见 `BANK_DOWNLOAD_PROTOCOL.md` §7。

## 6. 已知问题

- Rev2 使用 19.2 MHz 晶振，SSC 精确 32000 Hz、USB 48 MHz；30 分钟漂移实验见 `CLOCK_DRIFT_30MIN.md`。
- 密集并发声部超过复音时轮询抢占会有台阶（偷音咔哒），系统性修复暂缓。
