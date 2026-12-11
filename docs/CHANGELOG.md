# 变更记录（Changelog）

按主题汇总本轮工作。*(Bug 修复 / 功能 / 重构 / 诊断结论)*

## AVR32 烧写 / 调试工具链（pymcuprog + pyedbglib fork）
- `pyedbglib`：修正 AVR32 READ 为 command version 1；新增 SAB 地址空间/查询辅助、`set_bytes()`、`erase_section()`。
- `pymcuprog`：完成 AVR32 NVM provider（flash 页擦/写、芯片擦除、校验、reset）与 `at32uc3b0512` 器件模型。
- 新增 user page 读写/擦除、fuse 读与受保护的 fuse 写路径、逐页 `erase_section`。
- 新增 `python -m pymcuprog.avr32debug`：halt/run/step、寄存器/系统寄存器、内存、6 个 PC 断点、2 个数据断点（含地址+值）、continue、user page/fuses。
- 协议要点：AVR32GENERIC、SAB `0x5`（flash `0x80000000`）、BLOCK 小端字↔大端目标内存、FLASHC FCMD `CPB/EP/WP/EUP/WUP`、OCD DC/DS/BWC/BWA/BWD/DINST。
- 审计：24/24 自动化检查通过；完整固件烧写 + atprogram 独立 verify OK；Monitor Mode 跨会话恢复、值数据断点、GPF31 写/擦均实测通过。
- 新增实验性 GDB server（`python -m pymcuprog.gdbserver`）：Atmel `avr32-gdb` / 开源 `avr32-elf-gdb` 的 `target remote`、寄存器、内存读写、硬件断点/观察点、单步、Ctrl-C、detach；PC 映射 `RAR_DBG`，仅 RAM 可写。
- 按 EDBG 官方协议 DS50002630A 核对并修正：查询 `AVR32_USB_MAX_READ/WRITE`（`2^value`）决定 BLOCK 分块；CMSIS-DAP 分片改为向上取整并限制 1..15 包；补全 AVR32 failure code；`avr32debug info` 打印 USB 上限和 `AVR32_QUERY_COMMAND_VERSIONS`。
- 实机核对：工具报告 USB block 上限 1024；4 KiB 读/写按 4×1 KiB 分块通过（GDB server 约 80/58 ms）；`15:01` 确认 READ v1；`tools/jtagice3_reset.py` 可用 `END_SESSION(Reset=1)` 软件复位并重新枚举。
- 文档：新增 [`AVR32_FLASH_DEBUG.md`](AVR32_FLASH_DEBUG.md)，并归档 `AVR32UC_TRM_32002F.pdf`。

## 合成器（Synth_avr32.S）
- 修复上饱和钳位：`mov r5,32768` → `32767`（原先正峰会被存成 −32768）。
- 修复波表回绕边界：`brhs` → `brhi`（`newPos == len<<8` 时不再越界读到 +1 样本）。
- 输出重构：先输出 raw（预音量）→ `struct.mixOut` + `RawOutBuffer`（立体声交织 L=R），再用 `volume` 乘到 I2S 帧；固定预增益 `×48/256` 预留复音余量，消除中等音量削波。
- 逐条核对与 C 参考等价（插值、`mac`、`envelopePos`、寄存器保存、wave 指针），确认无算法错误。

## 音频采样 / DMA
- ADC 预分频按实际 PBA 计算（~2 MHz，原按错误的 12 MHz）；电位器加一阶 IIR 平滑。
- INTC/PDCA 初始化次序修正：PDCA 的 RCZ 中断与启动移到 `INTC_register_interrupt()` 之后。
- `audio_start()` 启动前按 TF 帧同步对齐；新增欠载检测→重对齐重启（避免随机换声道）。
- `RawOutBuffer` 立体声交织修复（此前误作单声道导致 `udi_audio_capture_write` 越界读取，录音全是垃圾）。

## 增益 / 音量 / LED
- 音量改为**只作用于 I2S/DAC**；USB 录音与 LED 用 raw（预音量）。
- LED VU：修复 **CUPD 只读读回=0** 的 bug（原先平滑被 /12.8 压暗）；改用 raw 峰值；清理未初始化的 PWM 通道 1 与误操作的 PA08 toggle。

## USB 复合设备（CDC + MIDI + UAC1 麦克风）
- 启用 `udc_start/attach`；实现复合描述符（6 接口/6 端点）。
- 描述符审计修复：CDC/MIDI/Audio 三个 **IAD**；MIDI MS 头 `wTotalLength` 与实际字节一致（4-jack=65）；等时端点 9 字节；UAC1 单声道 adaptive。
- CDC 回环 + 调试命令：`C`(统计) / `S·X`(电位器流) / `M`(DAC 静音)。
- UAC1 采集 SOF 逻辑：环形水位阈值 + 永远发满 32/33 包（避免短包“缺样本”声）。
- 实机验证（Windows 10）：CDC 枚举 COM、MIDI IN/OUT 可见、麦克风端点录音 32k 单声道正常。

## 实时性诊断
- 加 CPU 周期计数审计：合成每半块耗时、播放周期、欠载数、DAC 峰值/削波、活动声部数。
- 结论：`und=0`；48 MHz 下 POLY=24 时填充≈92%。主频可到 56 MHz（8 MHz 晶振上限），但复音需求仍超，故回退 48 MHz。

## 诊断结论（关键）
- 咔哒**不是削波**（clip=0），**不是 DAC/时钟/电源**（DAC 数据置零后咔哒消失）。
- 咔哒来自**偷音**：密集曲谱并发声部 > POLY，`NoteOnAsm` 抢占仍在发声的声部 → 台阶。主周期 ≈0.243 s（=乐谱音符间隔）。MIDI 低复音实测无咔哒。**偷音的系统化修复暂缓。**
- 电位器 ADC 噪声极小（σ≈0.3 LSB，平滑后稳定）。

## 重构
- `main.c` 由堆砌改为清晰函数分层；统一命名（`g_dac_buffer/g_active_half/g_fill_request/pot_read_filtered/...`）。
- 删除死代码（`compressEffect*`、`synth_wave` 等）。
- 拆分为模块：`app_audio` / `app_pot` / `app_led` / `app_console` / `app_midi` + 精简 `main.c`，并登记到 `.cproj`。结构见 `ARCHITECTURE.md`。
