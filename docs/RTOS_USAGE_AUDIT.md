# FreeRTOS 使用审计（当前固件）

> 审计对象：`8e36e60` / `91e52a3` 之后的固件
> 硬件：AT32UC3B0512，19.2 MHz，CPU/PBA 51.2 MHz，FreeRTOS tick 1 kHz
> 方法：代码审阅 + map/ELF + JTAG 读 `xFreeBytesRemaining` / `pxCurrentTCB` 实测

## 1. 当前任务布局

| 任务 | 优先级 | 栈 | 角色 | 阻塞方式 |
|---|---:|---:|---|---|
| `audio_task` | 4 | 1536 words / 6 KB | I2S DAC 渲染、USB 采集环形生产 | `ulTaskNotifyTake`（PDCA 半块通知，16 ms 超时兜底） |
| `app_ui_button_task` | 3 | 256 words / 1 KB | 按键 5 ms 采样/去抖 | `vTaskDelayUntil` |
| `led_task` | 3 | 256 words / 1 KB | VU/状态 LED 2 ms 刷新 | `vTaskDelay` |
| `PlayerTask` | 2 | 512 words / 2 KB | 曲谱时间线、按键事件 | `vTaskDelay(1)` + 实际 tick 差补偿 |
| `control_task` | 2 | 2048 words / 8 KB | CDC 下载、MIDI、电位器、1 s 调试行 | `vTaskDelay(1)` |
| idle | 0 | 1024 words / 4 KB | 空闲；USB ISR 也落在当前任务栈 | — |

队列：

- `PlayerNoteQueue`：32 × `synth_evt_t`，Player/MIDI → audio。
- `s_btn_q`：8 × `unsigned char`，按键 → Player。
- `udi_midi` RX：512 B 环形；`udi_cdc` RX/TX：ASF 内部双缓冲。
- `udi_audio` capture ring：2048 mono samples，SPSC（audio task 写、USB SOF ISR 读）。

实测：

```text
uxCurrentNumberOfTasks = 6
xFreeBytesRemaining = 1120
xMinimumEverFreeBytesRemaining = 1120
```

## 2. 做得好的地方

- **抢占式调度**：`configUSE_PREEMPTION=1`，音频优先级最高，渲染不被低优先级任务阻塞。
- **任务通知用于音频**：PDCA ISR → `vTaskNotifyGiveFromISR()`，audio task 用 `ulTaskNotifyTake(pdTRUE, ...)`，没有轮询 PDCA 状态。
- **SPSC 环形无锁**：`udi_audio` 生产/消费用 volatile head/tail + 编译器屏障，没有在音频路径上关中断。
- **MIDI RX 环形**：`udi_midi` 512 B，避免 USB 包间隔 <1 ms 时丢 NoteOff；控制任务批量解析。
- **队列做背压**：Player/MIDI 的 `xQueueSend` 允许短阻塞，audio task 更高优先级会及时排空。
- **SPI Flash 互斥**：外部 SPI 读（Player）和写（下载）共用 recursive mutex，避免 bit-bang 事务交错。
- **栈溢出检查**：`configCHECK_FOR_STACK_OVERFLOW=2` + `portSTACK_LIMIT_PADDING=32`；有 hook 打印。
- **tick 精确**：COUNT/COMPARE 51,200 cycles = 1 kHz；已修复 48 MHz 残留宏。
- **关键区使用克制**：音频路径没有 `portENTER_CRITICAL`，只在统计/短临界区使用。

## 3. 主要问题

### P1 — 堆只剩 1120 B，任务栈预算偏紧

- `configTOTAL_HEAP_SIZE = 24 KB`，6 个任务栈合计约 22 KB，另有 TCB/队列；
  实测 `xFreeBytesRemaining = 1120`，`xMinimumEverFreeBytesRemaining` 也是 1120。
- 再增加一个下载任务、放大队列或增加栈，很容易触发 `vApplicationMallocFailedHook()`。
- `control_task` 8 KB 明显偏大（它只做 CDC/MIDI/电位器/打印）；`audio_task` 6 KB、
  idle 4 KB 是有理由的，但应该用 high-water mark 验证。

**建议**：

1. 把 `uxTaskGetStackHighWaterMark()` 接到物理 UART 调试行；
2. 实测后把 `control_task` 降到 1024 words（4 KB），必要时 `PlayerTask` 降到 384–512；
3. 腾出的 heap 留给下载任务/更大的 MIDI 队列；
4. 若仍紧张，考虑 `configTOTAL_HEAP_SIZE` 加到 28 KB（SRAM 96 KB，当前 bss 约 44 KB，仍有空间）。

### P1 — Player/下载命令跨任务直接调用

`app_download.c` 在 control task 里直接调用：

- `PlayerStop()` / `PlayerPlay()` / `PlayerNext()` / `PlayerToggle()`
- `PlayerScoreCount()`（`I` 命令）
- `SynthBankReload()`（上传完成）

而 `PlayerTask` 同时在推进 `s_player`、`s_sscr`、`s_index`，audio task 可能在读
`s_pcm_base`/`s_pcm_bytes`。这些调用没有命令队列或互斥，属于逻辑竞争。

**建议**：

- 下载命令改成向 `app_ui_button_queue()` 投递 `UI_PLAY_FROM_START`、
  `UI_KEY3_LONG`、`UI_KEY2_SHORT` 等事件，由 PlayerTask 统一执行；
- `X` 上传顺序改为：先投递 stop 事件，等 `PlayerStatus()==STOP`，再置
  `g_flash_busy=1`，然后擦写；不要先置 busy（PlayerTask 会忽略 stop 事件）；
- `SynthBankReload()` 最好由 audio task 在下一次块开始时执行，或至少等
  audio 处理完 all-off 后的通知/延迟再调用。当前 20 ms 延迟是启发式。

### P1 — CDC 下载在 control task 里可能无限阻塞

`dl_write()` 最终调用 `udi_cdc_write_buf()`，该函数在 TX 空间不足时会一直等；
如果主机不读 CDC，control task 会卡死，MIDI/电位器/调试行全部停摆。
`X` 的 FLASHC 擦写也会长时间占用 control task。

**建议**：

- 增加独立的 `download_task`（优先级 1，栈 512 words），把 CDC 协议从
  control task 移出；control task 只保留 MIDI/电位器/调试；
- 或给 CDC TX 加 stream buffer + 低优先级 TX 任务，下载层只做非阻塞入队；
- 下载期间 `g_flash_busy` 已经能阻止 Player 起播，但不应阻止 MIDI/按键的
  基本服务。

### P2 — 周期性任务用 `vTaskDelay` 而不是 `vTaskDelayUntil`

- `control_task`：`vTaskDelay(1)` + 工作，实际周期略大于 1 ms，电位器 10 次
  采样不是严格 10 ms；
- `led_task`：`vTaskDelay(2)`，长期会漂移；
- `PlayerTask` 用实际 tick 差补偿，时间线本身不漂，但唤醒相位会漂。

**建议**：`control_task`/`led_task` 改用 `vTaskDelayUntil(&last, period)`；
PlayerTask 保持“实际 elapsed”方式（它已经按 tick 差推进）。

### P2 — ISR 唤醒没有立即 yield

`pdca_int_handler` 调用了 `vTaskNotifyGiveFromISR(..., &woken)`，但忽略 `woken`，
也没有 `portYIELD_FROM_ISR()`。原因是 AVR32 port 的 `portYIELD()` 是 `scall`，
不能在 ISR 里用。结果是 audio task 最坏要等下一个 tick（1 ms）才被调度。
半块周期是 8 ms，所以仍在预算内，但不是“立即唤醒”的最佳实践。

**建议**：

- 短期：在注释/文档里明确这是 port 限制，1 ms 延迟可接受；
- 长期：在 port 层实现一个安全的 ISR yield（例如置 pending 标志，在
  `portRESTORE_CONTEXT_OS_INT` 路径里处理），或调整 PDCA/音频块大小留更多余量。

### P2 — fault hook 只打印后死循环

`vApplicationMallocFailedHook()` / `vApplicationStackOverflowHook()` 打印后
`for(;;){}`。此时 USB 可能仍然枚举，但设备已经死了；现场无法自恢复。

**建议**：像 PIC32 的 `fault_trap()` 一样锁存 fault code，然后软件复位
（或至少让 STATUS LED 闪 fault code），并通过 UART/`K` 报告上次 fault。

### P3 — 音符队列容量与丢事件策略

- `PlayerNoteQueue` 32 项；密集 MIDI/曲谱在一个 8 ms 音频块内可能产生超过
  32 个事件，`xQueueSend` 阻塞 2–5 ms 后失败会丢事件（NoteOff 丢失会挂音）。
- 目前靠“audio task 优先级最高”+短阻塞缓解，但没有监控队列高水位。

**建议**：把队列加到 64 项（heap 允许的话），或在 `xQueueSend` 失败时统计并
优先丢 NoteOn、保留 NoteOff；把队列高水位加入 UART 诊断。

### P3 — 任务句柄没有保存，缺少运行时诊断

`main.c` 的 `create_task()` 把 `xTaskCreate` 的 handle 参数传 `NULL`，因此
无法在运行时调用 `uxTaskGetStackHighWaterMark()` 或打印任务状态。

**建议**：保存 5 个任务句柄，在 1 s 调试行里输出 `heap=` 和各任务 high-water
mark；这比事后猜栈大小可靠。

### P3 — 其他小项

- `Player.c` 的 `emit()` 注释说“audio task 比 Player 优先级低”，实际 audio 是
  优先级 4（更高），注释误导；行为本身没问题。
- `vPortEndScheduler()` 空实现、`pvPortRealloc()` 未使用；可删或标注。
- `configUSE_TIMERS/EVENT_GROUPS/STREAM_BUFFERS` 都关着；当前不需要，但
  CDC TX 如果做非阻塞队列，stream buffer 是合适工具。
- `spi_flash` 的 recursive mutex 在调度器启动前创建，`flash_lock()` 用
  `xTaskGetSchedulerState()` 跳过，逻辑正确；但 `s_bus` 创建失败时没有告警。

## 4. 建议的优先级

1. **先加诊断**：任务句柄 + heap + high-water mark 到 UART；再决定缩哪个栈。
2. **Player 命令串行化**：下载命令走 PlayerTask 队列；`X` 的 stop→busy→擦写→reload
   顺序修正。
3. **下载任务独立**（或至少 CDC TX 非阻塞），避免 control task 被 CDC/FLASH 拖死。
4. **周期任务 `vTaskDelayUntil`**、fault hook 复位、队列容量/丢事件策略。
5. 最后再考虑 ISR 立即 yield（port 级改动，收益 1 ms，风险较高）。

## 5. 结论

当前 RTOS 用法整体是“能用且音频路径干净”的：优先级、通知、SPSC 环形、
队列背压和 tick 都做得不错。但**资源预算和跨任务边界**还没有达到最佳实践：

- heap 只剩 1.1 KB，新增任务/队列风险高；
- Player/下载/audio 之间存在直接跨任务调用；
- CDC 下载和 FLASHC 操作会阻塞 control task；
- 缺少 stack/heap 运行时诊断。

先把诊断和 Player 命令串行化补上，再谈进一步的 RTOS 特性（timers、
event groups、stream buffer、tickless）才有意义。
