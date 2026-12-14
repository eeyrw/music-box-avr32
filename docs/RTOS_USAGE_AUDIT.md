# FreeRTOS 使用审计（当前固件）

> 审计对象：`b475f4c` 之后的 Round-3 固件
> 硬件：AT32UC3B0512，19.2 MHz，CPU/PBA 51.2 MHz，FreeRTOS tick 1 kHz
> 方法：代码审阅 + map/ELF + JTAG 读 `xFreeBytesRemaining` / `pxCurrentTCB` 实测

## 1. 当前任务布局

| 任务 | 优先级 | 栈 | 角色 | 阻塞方式 |
|---|---:|---:|---|---|
| `audio_task` | 4 | 1536 words / 6 KB | I2S DAC 渲染、USB 采集环形生产 | `ulTaskNotifyTake`（PDCA 半块通知，16 ms 超时兜底） |
| `app_ui_button_task` | 3 | 256 words / 1 KB | 按键 5 ms 采样/去抖 | `vTaskDelayUntil` |
| `led_task` | 3 | 256 words / 1 KB | VU/状态 LED 2 ms 刷新 | `vTaskDelayUntil` |
| `PlayerTask` | 2 | 512 words / 2 KB | 曲谱时间线、按键事件 | `vTaskDelay(1)` + 实际 tick 差补偿 |
| `control_task` | 2 | 1024 words / 4 KB | MIDI、电位器、1 s 调试行 | `vTaskDelayUntil` |
| `download_task` | 1 | 384 words / 1.5 KB | CDC 下载协议、FLASHC 擦写 | `vTaskDelay(1)` + 接收超时 |
| idle | 0 | 1024 words / 4 KB | 空闲；USB ISR 也落在当前任务栈 | — |

队列：

- `PlayerNoteQueue`：64 × `synth_evt_t`，Player/MIDI → audio。
- `s_btn_q`：8 × `unsigned char`，按键 → Player。
- `udi_midi` RX：512 B 环形；`udi_cdc` RX/TX：ASF 内部双缓冲。
- `udi_audio` capture ring：2048 mono samples，SPSC（audio task 写、USB SOF ISR 读）。

审计时（修复前）实测：

```text
uxCurrentNumberOfTasks = 6
xFreeBytesRemaining = 1120
xMinimumEverFreeBytesRemaining = 1120
```

Round-2 把 control stack 从 8 KB 降到 4 KB，并把 heap/high-water 接入 UART 后：

```text
heap=5216 hwa=1453 hwp=450 hwc=939 hwb=197 hwl=205
```

Round-3 把 CDC 下载移到独立任务（768→384 words）并把音符队列加到 64 项后：

```text
heap=3488 hwa=1453 hwp=456 hwc=938 hwd=187 hwb=197 hwl=204
```

（hwa/hwp/hwc/hwd/hwb/hwl 是各任务最小剩余栈，单位 words；数字越大越安全。
`hwd=187` 是在完整上传 30 KB bank（含擦除/编程/CRC）之后的值。）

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

### P1 — 堆/栈预算（Round-2/3 已缓解）

- 修复前：`configTOTAL_HEAP_SIZE=24 KB`，6 个任务栈约 22 KB，
  `xFreeBytesRemaining=1120`。
- Round-2：control stack 8 KB → 4 KB，heap **5216 B**。
- Round-3：新增 384-word download task 后反而释放了 control 的下载栈余量，
  heap **3488 B**；UART 每行输出
  `heap= hwa= hwp= hwc= hwd= hwb= hwl=`。
- 实测 high-water：audio 1536 栈还剩 **1453 words**，Player 512 剩 **456**，
  control 1024 剩 **938**，download 384 剩 **187**，button/led 256 各剩
  **197/204**。
- 这说明各任务余量健康；`download_task` 的 187 words 是完整 bank 上传后的最低值，
  不再继续压缩。

### P1 — Player/下载命令跨任务直接调用（Round-2 已修复）

- `P/S/N/B/T` 现在只向 `app_ui_button_queue()` 投递事件，由 PlayerTask 执行；
- `X/W` 先投递 stop，等 `PlayerStatus()==STATUS_STOP`，再置 `g_flash_busy=1`，
  然后擦写；
- 上传完成不再从 control task 直接 `SynthBankReload()`，而是投递
  `SYNTH_EVT_BANK_RELOAD`，由 audio task 在下次排空事件时执行；
- 仅 `PlayerScoreCount()`（`I` 命令）仍是只读直接调用，风险低。

### P1 — CDC 下载在 control task 里可能无限阻塞（Round-3 已修复）

`dl_write()` 最终调用 `udi_cdc_write_buf()`，该函数在 TX 空间不足时会一直等；
`X` 的 FLASHC 擦写也会长时间占用任务。现在 CDC 协议、bank 擦写和 SPI 上传都在
独立的低优先级 `download_task`（384 words，优先级 1）里，`control_task` 只保留
MIDI/电位器/调试行。主机不读 CDC 或上传进行中都不会再拖死 MIDI、按键和调试输出。

实测完整上传 v8 合成 MusicBox ~58k bank（58,340 B）后：

```text
R -> OK -> K state=1 len=58340
heap=3488 ... hwd=187 ...
```

`download_task` 在 384 words 栈下还剩 187 words，足够覆盖 FLASHC 页写路径。
`X` 前仍会投递 stop 并等待 `STATUS_STOP`；`g_flash_busy` 阻止 Player 起播；
上传完成通过 `SYNTH_EVT_BANK_RELOAD` 交给 audio task 重载音色库。

### P2 — 周期性任务用 `vTaskDelay` 而不是 `vTaskDelayUntil`（Round-2 已修复）

- `control_task`、`led_task` 已改为 `vTaskDelayUntil`；
- `PlayerTask` 保持“实际 elapsed”方式（按 tick 差推进，时间线不漂）。

### P2 — ISR 唤醒没有立即 yield（已确认，1 ms 延迟可接受）

`pdca_int_handler` 调用了 `vTaskNotifyGiveFromISR(..., &woken)`，但忽略 `woken`，
也没有 `portYIELD_FROM_ISR()`。AVR32 port 的 `portYIELD()` 是 `scall`，只能在
任务上下文使用；在 ISR 里执行会绕过 `_int0` 的 `rete`，破坏中断栈帧。因此
这里**有意不 yield**，audio task 最坏等下一个 1 ms tick 才运行。

半块周期是 8 ms（256 帧 @ 32 kHz），1 ms 延迟仍在预算内；`u=0`（underruns）
和 `fmax` 远小于 8 ms 也验证了余量。若以后要缩短延迟，应在 port 层实现
“ISR 置 pending 标志、由异常返回路径处理”的安全 yield，而不是直接 `scall`。

### P2 — fault hook 只打印后死循环（Round-3 已修复）

`configASSERT()`、`vApplicationMallocFailedHook()`、`vApplicationStackOverflowHook()`
和任务创建失败现在统一调用 `mb_fault_halt()`：

- 故障码、任务名/文件行号写入固定 SRAM `0x00016F00`（主栈下方的保留区，
  带 magic + 反码，冷启动随机值不会误判）；
- 关闭中断后用轮询 UART 打印 `FAULT code=... where=...`；
- 使能 WDT（PSEL=18，约 4.5 s）复位；
- 下次启动由 `mb_fault_report_boot()` 打印 `PREV FAULT ...` 并清 magic。

WDT 细节：UC3B 的 WDT 由 RCSYS（115 kHz）驱动，`TWDT=2^(PSEL+1)/fRC`；
`_stext` 在 115 kHz RC 下清 ~40 KB .bss 约需 0.35 s，所以 PSEL 必须远大于
启动时间，否则 WDT 会在启动阶段反复复位。使能后必须写 `WDT.clr=0` 清计数器，
`main()` 第一行 `mb_wdt_disable()` 关闭上次复位遗留的 WDT。

可用 CDC `F` 命令注入一次测试故障，验证 `FAULT -> WDT reset -> PREV FAULT`
全路径（故障码 99）。

### P3 — 音符队列容量与丢事件策略（Round-3 已修复）

- `PlayerNoteQueue` 从 32 项加到 64 项；heap 仍剩 3488 B。
- 音频任务优先级最高，会在每个 8 ms 块及时排空；64 项覆盖密集 MIDI 突发。
- 若将来仍出现丢事件，再考虑“统计丢弃 + 优先保留 NoteOff”，当前无证据需要。

### P3 — 任务句柄没有保存，缺少运行时诊断（Round-2 已修复）

`create_task()` 现在返回并保存 6 个任务句柄，1 s 调试行输出
`heap= hwa= hwp= hwc= hwd= hwb= hwl=`，可直接观察加载/上传后的最低余量。

### P3 — 其他小项

- `Player.c` 的 `emit()` 注释说“audio task 比 Player 优先级低”，实际 audio 是
  优先级 4（更高），注释误导；行为本身没问题。
- `vPortEndScheduler()` 空实现、`pvPortRealloc()` 未使用；可删或标注。
- `configUSE_TIMERS/EVENT_GROUPS/STREAM_BUFFERS` 都关着；当前不需要，但
  CDC TX 如果做非阻塞队列，stream buffer 是合适工具。
- `spi_flash` 的 recursive mutex 在调度器启动前创建，`flash_lock()` 用
  `xTaskGetSchedulerState()` 跳过，逻辑正确；但 `s_bus` 创建失败时没有告警。

## 4. 建议的优先级

1. ~~先加诊断~~（Round-2 完成）。
2. ~~Player 命令串行化~~（Round-2 完成）。
3. ~~下载任务独立~~（Round-3 完成）。
4. ~~周期任务 `vTaskDelayUntil`、fault hook 复位、队列容量~~（Round-2/3 完成）。
5. ISR 立即 yield：收益 1 ms，风险较高，暂不做；已记录为 port 限制。

## 5. 结论

当前 RTOS 用法整体是“能用且音频路径干净”的：优先级、通知、SPSC 环形、
队列背压和 tick 都做得不错。Round-2/3 之后：

- heap 从 1120 B 提升到 3488 B（下载任务独立 + 栈收紧）；
- Player/下载/audio 的跨任务边界已收紧：命令走 PlayerTask，bank reload 走
  audio task，CDC/FLASHC 走独立 download task；
- fault 不再静默死循环：故障码锁存、UART 报告、WDT 复位、下次启动回放；
- ISR 不立即 yield 是 AVR32 port 的已知限制，1 ms 延迟在 8 ms 半块预算内。
