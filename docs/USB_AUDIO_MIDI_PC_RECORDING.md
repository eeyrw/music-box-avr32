# USB Audio / MIDI 与“PC 直录音”设计分析

> 目标器件：AT32UC3B0512（AVR32 UC3B，Full-Speed USB 2.0 Device）
> 现有音频：软件波表合成 → SSC(I2S) 32 kHz/16-bit 立体声 → 外部 I2S DAC/功放
> 本文基于数据手册、DFP 头文件、以及 Microchip 应用笔记 AVR32716（UC3 USB Audio Class）整理。
>
> **2026-12 当前实现更新**：硬件已改为 **19.2 MHz 晶振**（Rev2）。PLL0 = 51.2 MHz、
> SSC DIV=25 → **精确 32000 Hz**；PLL1 = 48 MHz → USB。8 MHz/32609 Hz 的分析仅作历史参考。
> UAC1 端点现为 **Asynchronous**（`bmAttributes=0x05`），`wMaxPacketSize=66`，无反馈端点；
> packetizer 按环形缓冲水位发 31/32/33 样本（正常 32）。详见 `docs/UAC_Review.md` 与
> `docs/AUDIT_FINDINGS.md` 的 Round-5 记录。

---

## 1. 当前工程 USB 现状

- USB 栈：ASF **仅集成了 vendor 类**（`src/ASF/common/services/usb/class/vendor/...`，`udi_vendor`）。
- 工程里**没有** USB Audio 或 USB MIDI 类驱动。
- `main()` 里 `udc_start()/udc_attach()` 被注释掉——**当前 USB 根本没启动**。
- `conf_usb.h`：VID/PID 用 Atmel 的 vendor-class PID，`USB_DEVICE_ATTR = SELF_POWERED`，端点配置 `UDI_VENDOR_EPS_SIZE_ISO_FS = 256`。
- USB 时钟：`CONFIG_USBCLK_SOURCE = PLL1`，`CONFIG_USBCLK_DIV = 1`（需确认最终为 48 MHz）。

---

## 2. 硬件能力（datasheet / DFP）

- UC3B USBB：Full-Speed USB 2.0 Device（12 Mbps），带 OTG（B 系列），专用 DMA。
- **端点数量：7**（`AVR32_USBB_EPT_NUM 7`，含 EP0）。
- **支持等时（Isochronous）端点**：`AVR32_USBB_EPTYPE_ISOCHRONOUS = 0x1`（UECFGx.EPTYPE）。
- 音频外设：SSC(I2S) + 内部 ABDAC 两种；本板用 SSC→外部 I2S DAC(MAX98357A)。
- 带宽核算（FS）：立体声 16-bit @ 32 kHz = 32000×2×2 = **128 KB/s ≈ 1.02 Mbps**，远小于 12 Mbps；44.1/48 kHz 也轻松（~1.5 Mbps）。
- 结论：**硬件满足 USB Audio（等时）与 USB MIDI（批量）**，端点预算也够（音频 IN 1 + MIDI IN/OUT 2 + 控制 1 = 4，≤7）。

---

## 3. 软件资源：ASF 的 USB Audio / MIDI

### 3.1 USB Audio Class（UAC1）——ASF 有现成实现
Microchip 应用笔记 **AVR32716（doc32139）** 就是 UC3 的 USB Audio Class 实现：
- 枚举为 **“Stereo headset with Microphone”**（Audio + HID consumer）。
- 明确支持 **AT32UC3B0xxx / B1xxx**。
- 使用 **USB Audio Class v1**（跨 Win/mac/ Linux 兼容性最好）。
- 支持 32 / 44.1 / 48 kHz（在描述符里声明）。
- 有 Mic（device→host，等时 IN）通路——**正是“PC 直录”需要的方向**。
- 关键限制与做法（见第 4 节）。

ASF 路径（3.x）：`common/services/usb/class/audio/device/...` + 示例
`.../class/audio/examples/example_device/`（含 `device_audio_task.c`、`usb_stream_player.c` 等）。
> 注意：这些文件**不在当前工程**里，需要从完整 ASF 3.52 源码（ASF 安装包或 GitHub 上的 atmel-asf / atmel-asf-projects）拷入并按本板裁剪。

### 3.2 USB MIDI——ASF 没有现成类
- ASF 的官方 USB device 类为 HID/MSC/CDC/PHDC/**Audio**/Vendor，**没有 `udi_midi`**。
- 社区常见做法（AVR Freaks）：以 **Composite Device** 模板为基础，参照 CDC 串口类自写 **MIDIStreaming** 类（属于 Audio 类的一个子类），使用**批量端点**收发 4 字节 USB-MIDI 事件包。
- 工作量：中等（描述符 + 类请求 + 4 字节打包/解包 + 与合成器事件对接）。无等时/时钟同步烦恼。

---

## 4. 核心技术问题：采样率与时钟同步（决定可行性）

AVR32716 明确指出并处理了这些点：

1. **UC3 不能把 DAC 时钟锁到 USB 的 1 ms SOF**（不能做 synchronous 端点）。历史方案曾用 adaptive；当前 Rev2 采用更符合独立 I2S 时钟的 **asynchronous** IN。
2. 音频数据是**等时传输**，对时钟误差极敏感（最小瑕疵都能听出）。
3. 数据率匹配有四种方法：
   - **Method A：插入/删除样本**（最简单、RAM/CPU 少；100 ppm 误差约每 208 ms 补/删一个样本）。
   - **Method B：外部时钟合成器**（如 CS2200，±0.5 ppm，1:1 完美，但要加 BOM）。
   - **Method C：自适应重采样**（DSP 重采样，效果好但有失真、耗 CPU/RAM）。
   - **Method D：feedback 端点**（WinXP 支持不佳）。

**本板特有的难点——SSC 分频是整数：**
- SSC 实际采样率 `Fs = FPBA / (2·DIV·Nch·bits)`，`DIV` 只能取整。
- PBA≈48 MHz（OSC0 8 MHz → PLL0×6），`2·2·16=64`，故 `Fs = 48e6/(64·DIV)`：
  - 32 kHz 需要 `DIV≈23.44` → 取 23/24 时实际约 **32.6 kHz / 31.25 kHz**（偏差可达 ~±2%）；
  - 能整除的“干净”频率例如：`DIV=25 → 30.0 kHz`、`DIV=20 → 37.5 kHz`、`DIV=15 → 50.0 kHz`、`DIV=16 → 46.875 kHz`；44.1k/48k 在 48 MHz 下无法整数得到。
- AVR32716 表 8-1 也显示：32 kHz 标称实际 32340 Hz（+1.06%，该例 PBA 62 MHz）。对本地 DAC 只是音准略偏；但**对 USB Audio 意味着设备实际产率 ≠ 描述符声明的 32 kHz**，用 Method A 需按真实差值频繁补/删，可能可闻。

### 因此，做“USB 直录”前必须先定：
- **要么** 让 USB 描述符声明**实际达到的采样率**（按 `DIV` 反算）；
- **要么** 选一个 48 MHz 下能整除的采样率（如 30 kHz/37.5 kHz/50 kHz），且主机/驱动接受；
- **要么** 加外部时钟合成器（CS2200 类）获得任意精确频率（最佳，加成本）；
- **要么** 走 **USB-MIDI + PC 软音源**，彻底绕开等时/时钟问题（见下）。

---

## 5. 方案对比

| 方案 | PC 端看到 | 直录内容 | 时钟/同步 | 工作量 | 备注 |
|------|-----------|----------|-----------|--------|------|
| A. USB Audio（UAC1 Mic，等时 IN） | USB 声卡/麦克风 | 设备真实合成音频 | 需处理（adaptive + Method A/B/C） | 中高（引入 ASF audio 类 + 裁剪） | 真正的“直录”；需解决第 4 节采样率问题 |
| B. USB MIDI（批量 IN/OUT，自写 MIDIStreaming） | USB MIDI 设备 | PC 软音源渲染（非设备原始音频） | 无（批量，天然可靠） | 中（自写类 + 打包） | 音质最佳、最省事；可双向（PC 也能演奏设备） |
| C. 复合 Audio + MIDI（IAD） | 一个音频设备 + 一个 MIDI 设备 | A + B 兼得 | 同 A | 高 | 最终理想形态；端点仍够 |
| D. 自定义 Vendor + PC 驱动 | 私有设备 | 任意 | 自定制 | 高（要写 PC 驱动/ASIO） | 不推荐（非免驱） |

---

## 6. 建议路线（分阶段）

1. **Phase 0 — 点亮 USB**
   - 取消 `udc_start()/udc_attach()` 注释；处理 VBUS 检测/上拉。
   - 校验 USB 时钟严格 48 MHz（CONFIG_PLL1/USBCLK 计算与实测）。
   - 先用现有 vendor 类确认枚举正常。
2. **Phase 1 — USB-MIDI（性价比最高，先落地）**
   - 基于 Composite 模板新增 `MIDIStreaming` 类（批量 IN/OUT）。
   - 设备→PC 发送 NoteOn/Off/CC（把 `NoteOnAsm`/乐谱事件镜像成 MIDI）；PC 收 MIDI 后可用任意软音源录音/编辑。
   - PC→设备 MIDI IN 可用来“外部演奏”。
3. **Phase 2 — USB Audio（UAC1 麦克风/声卡）实现直录**
   - 引入 ASF audio device 类，裁剪为本板：仅 **capture（device→host，等时 IN）**（或再加 playback）。
   - 采样率策略按第 4 节三选一（声明实际率 / 选可整除率 / 加 CS2200）。
   - 用 **异步 IN + 2048 样本 SPSC 环形 + PI 水位控制**：每 SOF 按水位发
     31/32/33 个样本（正常 32），帧率微调 ±100 per-mille；IN 包预提交。
4. **Phase 3 — 复合 Audio + MIDI**（IAD 描述符），一根线同时录音+控制。

### 直录数据通路（当前实现）
```
audio_task 渲染半块（256 帧 / 8 ms）
        ├──────────────► SSC/PDCA → I2S DAC → 喇叭
        └── comp → RawOutBuffer → udi_audio_capture_write()
                                   │ （压缩后、预音量；L/R 下混单声道）
                                   │ 2048-sample SPSC ring（生产者）
                         每 1 ms USB SOF（SOF ISR，消费者）
                                   │ PI 水位控制：31/32/33 样本帧
                                   │ 预提交 IN 包，避免 IN token 空转
                                   ▼
                         USB 等时 IN 端点 0x86 → PC（录音）
```
- 生产者=SSC/PDCA 时钟，消费者=USB SOF 主机时钟；PI 环按水位把读相位
  微调 ±100 per-mille，产生偶发的 31/33 样本帧，而不是删/插样本。
- 静音/underrun 时补 0；溢出时丢样本。

### 端点分配（已实现）
- EP0：控制。
- CDC：COMM **0x83**，data **IN 0x81 / OUT 0x02**（下载口）。
- MIDIStreaming：**BULK IN 0x84 / BULK OUT 0x05**。
- AudioStreaming：**ISO IN 0x86**（capture，Asynchronous）。
- 共 6 个数据端点；用 **IAD** 组合成单一复合设备。

---

## 7. 待办 / 风险 / 需确认

**风险 / 待核实**
- USB 时钟是否严格 48 MHz（PLL1 配置与 `CONFIG_USBCLK_DIV` 需实测/查 ASF 计算）。
- 建议位（上拉）/VBUS 检测在本板（电池 + USB 供电）上的接法需对照原理图确认。
- SSC 整数分频导致的真实采样率偏差（见第 4 节），是 USB Audio 直录能否“干净”的关键。
- ASF audio 类需从完整 ASF 3.x 移植，注意与本工程 ASF 版本一致。
- 供电：当前 `SELF_POWERED` 与电池供电/充电路径需梳理（USB 枚举时电流声明）。

**需要确认的产品问题**
1. “PC 直录”指 **录设备真实的合成音频**（→ 必须做 USB Audio/UAC），还是 **录演奏（MIDI+软音源）** 即可（→ MIDI 最省事）？
2. 采样率要求：可接受 30/37.5/50 kHz 之一（48 MHz 可整除），还是必须 44.1/48 kHz（→ 需外部时钟合成器或重采样）？
3. 是否要同时保留 **PC→设备播放**（USB Audio OUT）与 **PC→设备 MIDI IN**？
4. 是否一根线同时要 **Audio+MIDI 复合**（最终形态）？

**参考**
- Microchip AVR32716: AVR UC3 USB Audio Class（doc32139）
- AVR32788: 32-bit AVR How to use the SSC in I2S mode（doc32127）
- ASF USB Stack Manual（AT09331）
- AT32UC3B 数据手册 USB/USBB 章节（doc32059）

---

## 8. 已确定方向与“真的 32k”问题（关键）

> 时钟树、PLL 约束、候选晶振与 19.2 MHz 配置的完整推导见 **`docs/CLOCK_RESEARCH.md`**。

**产品方向（已确认）**：做 **UAC1 麦克风直录**（设备→PC 等时 IN），采样率用合成器的 32 kHz。

### 8.1 但硬件上拿不到“精确 32.000 kHz”

计算链（来自实际代码/时钟配置）：
- OSC0 = 8 MHz，PLL0：`mul=6, div=1` → VCO = 48 MHz，ASF 再 ×2 后输出 ÷2 → **PBA = 48 MHz**。
- SSC 分频（`ssc_i2s.c`）：`DIV = (PBA + bit_rate)/(2·bit_rate)`，其中 `bit_rate = 2·Fs·frame = 2·32000·16 = 1.024 MHz`
  → `DIV = (48e6+1.024e6)/(2.048e6) = 23.94 → 23`
- 实际采样率：`Fs = PBA/(2·DIV·Nch·Bits) = 48e6/(2·23·2·16) = 32,608.7 Hz`
  → **比标称 32 kHz 高约 +1.90%（≈+0.33 半音）**。

> 注意：如果 PBA 是 12.288 MHz，则 `DIV=6` 恰好 `Fs=32000.000`（精确）。但现在 PBA=48 MHz，整数分频只能落在 32.6k 或 31.25k，拿不到 32.000k。8 MHz 晶振经整数 PLL/分频也无法得到 2.048 MHz 的整数倍，所以**从此晶振无法精确生成 32k**。

### 8.2 这对 USB 直录意味着什么

USB 等时 IN 若**声明 32000**，而实际产率是 32608 Hz：
- 每秒多出约 **609 个立体声样本**；用 Method A（补/删样本）约 **每 1.6 ms 删一个样本** → 基本等于边带抽取，会有明显粗糙/混叠，**不推荐**。

更干净的三条路（择一）：
1. **声明实际采样率（推荐，零重采样）**：UAC1 描述符的采样率是 3 字节整数，可写 **32609**（运行时按 `PBA`/`DIV` 反算）。设备与 USB 1:1，无补删样本、无失真；录音文件是 32609 Hz（DAW 普遍支持任意采样率，或 PC 侧再无损重采样到 48k）。缺点：不是“标准 32k”。
2. **加外部音频时钟**（如 12.288 MHz 晶振或 CS2200 类合成器）让 SSC 精确出 32000/48000 —— 最佳质量，但需改硬件/BOM。
3. **设备内/主机侧重采样 32609→32000/48000**（Method C）—— 无需改硬件，但有重采样代价（CPU/质量）。

### 8.3 UAC1 麦克风直录的落地规格（按方案 1）

- 采样：**实际率**（≈32.6 kHz），16-bit，立体声（或单声道也可）。
- 端点：
  - EP0 控制；
  - AudioControl 接口（无端点）；
  - AudioStreaming 接口：**等时 IN** 端点（如 0x81），FS 每帧样本数 = round(Fs/1000)（约 32–33）。
- 数据通路：`SynthAsmFrame` 产出的同一批 int16 样本 → 除送 SSC/PDCA 外，另送入 USB 音频环形缓冲；USB SOF 每 1 ms 取一包。因声明的是真实率，环形缓冲只需吸收抖动，无需按节拍补删。
- 复用 ASF audio 设备类（AVR32716），裁剪为**仅 capture（麦克风）**通路；不需要外部 mic，直接把合成器样本喂给 mic 流。
- 兼容性：UAC1 免驱（Win/mac/Linux）。

### 8.4 实现阶段

1. **Phase 0**：启用 USB（`udc_start()/udc_attach()`）、确认 48 MHz USB 时钟、VBUS/上拉、用现有 vendor 类验证枚举。
2. **Phase 1**：引入 ASF audio 设备类（UAC1），配置为麦克风 IN，描述符写实际采样率；把合成器样本接入 capture 环形缓冲。示波器/PC 录音验证。
3. **Phase 2**（可选）：加 USB-MIDI（自写 MIDIStreaming）做复合设备；再加 Audio OUT（PC→设备播放）。

### 8.5 需你拍板

- 采样率呈现方式：**声明真实率 ~32609（推荐，无瑕疵）** / 强制标称 32000 并补删样本 / 加外部时钟做精确 32000 或 48000。
- 录音声道：立体声 or 单声道。
- 是否需要同时支持 PC→设备播放（Audio OUT）。

---

## 9. 实施规格（已确认：导入 ASF 源 + 自写 MIDI，先编译验证）

> 结论：UC3B 的 UDC 核心支持多接口（`udc_ptr_conf->udi_apis[iface_num]`），可做复合。当前精简 ASF 只带 vendor 类；CDC/Audio 需导入、MIDI 需自写。

### 9.1 里程碑（每一步以 Atmel Studio 干净编译为准）

1. **M1 — CDC 调试串口**（先做）
   - 导入 ASF 3.52：`common/services/usb/class/cdc/device/` 下
     `udi_cdc.c/.h`、`udi_cdc_desc.c`、`udi_cdc_conf.h`，以及依赖
     `common/services/usb/usb_protocol_cdc.h`（如缺）。
   - `conf_usb.h`：定义 `USB_DEVICE_SERIAL_NAME`、`USB_DEVICE_NB_INTERFACE`、`USB_DEVICE_MAX_EP`、
     `UDI_CDC_*_EP_0 / *_IFACE_NUMBER_0`、`UDI_CDC_ENABLE_EXT/DISABLE_EXT`、`UDI_CDC_DEFAULT_*`、
     `#include "udi_cdc_conf.h"`。
   - 把 `printf` 重定向到 `udi_cdc_putc`（调试串口）。
2. **M2 — USB MIDI**（自写 MIDIStreaming 类，批量 IN/OUT；4 字节事件包）
   - 描述符：AudioControl(空) + MIDIStreaming(InJack/OutJack/Endpoint)。
   - 与 `NoteOnAsm`/乐谱事件对接发送；可选接收 PC 的 MIDI IN。
3. **M3 — USB Audio（UAC1 麦克风直录）**
   - 导入 ASF audio device 类并裁剪为**仅 capture（等时 IN）**；采样率见第 8 节。
   - 数据通路：`SynthAsmFrame` 产出的 int16 样本 → USB 音频环形缓冲（见 8.3）。
4. **M4 — IAD 复合**：把 CDC(2 接口) + MIDI(1) + Audio(2) 合成一个设备。

### 9.2 复合端点/接口规划（端点总数 7 内）

| 功能 | 接口号 | 端点 |
|------|--------|------|
| CDC Comm | 0 | EP3 IN (interrupt, notify) |
| CDC Data | 1 | EP1 IN / EP2 OUT (bulk) |
| MIDI | 2 | EP4 IN / EP5 OUT (bulk) |
| AudioControl | 3 | 无 |
| AudioStreaming(capture) | 4 | EP6 IN (isochronous) |

（编号可调；M1 阶段先用 CDC 占 4,5,6 之类，后续统一。）

### 9.3 已知风险 / 约束（当前只能编译验证）

- 无法在本机验证 USB 枚举/音频流，需你在板上确认；我只保证编译通过。
- ASF audio 类导入需与本工程 ASF 3.52 版本一致，且要裁剪到 UC3B + 本板。
- USB 时钟必须严格 48 MHz（PLL1），USBB 的 GCLK 分频需核实（勿得到 24 MHz）。
- 若改用 19.2 MHz 晶振（见第 8 节）可获得精确 32 kHz + 48 MHz，无需重采样。
- 供电：`SELF_POWERED` 与电池/USB 供电路径需梳理；量产改自定义 VID/PID。

---

## 10. 实施进度（编译级验证）

### M1 — CDC 调试串口：完成 ✅
- 导入 ASF 3.52：`class/cdc/usb_protocol_cdc.h` + `class/cdc/device/{udi_cdc.c,udi_cdc_desc.c,udi_cdc.h,udi_cdc_conf.h}`。
- `conf_usb.h` 改 CDC；`asf.h` 换 `udi_cdc.h`；`main.c` 使能 `udc_start/udc_attach`；`.cproj` 换编译项+include 路径。
- 编译通过；map 中 vendor 0 处、`udi_api_cdc_*` 已链入；`text 227348 / bss 8536`。

### M2 — USB-MIDI（CDC+MIDI 复合）：完成 ✅
- 新增自写 MIDIStreaming 类：`class/midi/device/{udi_midi.h,udi_midi.c}`（AudioControl + MIDIStreaming，bulk EP4 IN / EP5 OUT，4 字节事件包）。
- 新增复合描述符 `class/composite/udi_composite_desc.c`：
  - IF0 CDC Comm(EP3 IN) / IF1 CDC Data(EP1 IN,EP2 OUT) / IF2 MIDI AC / IF3 MIDI MS(EP4 IN,EP5 OUT)
  - `udi_apis[4]` + `udc_config`；`USB_DEVICE_NB_INTERFACE=4`、`USB_DEVICE_MAX_EP=5`。
- `conf_usb.h` 改为复合端点/接口定义（不再用单类 `udi_cdc_conf.h`）。
- 编译通过；map 中 `udi_midi/udi_api_midi/udi_composite` 共 73 处；`Program Memory 229092 bytes (43.7%)`。
- MIDI 拓扑采用 TinyUSB 规范 4-jack 结构：AC 头 `wTotalLength=9`（不含 jack）；MS 内含 IN embedded(id1) + IN external(id2) + OUT embedded(id3←IN ext id2) + OUT external(id4←IN emb id1)；bulk 端点描述符 9 字节；MS `wTotalLength=0x41`（必须 = 实际字节 `7+30+2×(9+4+1)`）；CS 端点分别关联 IN emb id1(O) / OUT emb id3(I)。**MS 头 wTotalLength 必须与实际字节数完全相等**，否则 Windows 报 `STATUS_DEVICE_CONFIGURATION_ERROR`。
- 已加字符串描述符：Manufacturer / Product / Serial（设备描述符 iManufacturer/iProduct/iSerialNumber=1/2/3）。

### M3 — USB Audio (UAC1 麦克风直录)：完成 ✅
- 新增自写 UAC1 采集类：`class/audio/device/{udi_audio.h,udi_audio.c}`（AudioControl + AudioStreaming，单个等时 IN EP6，**无反馈端点**，**asynchronous**）。
- 设备端每 SOF 从环形缓冲取 31/32/33 帧（正常 32，按水位 PI 微调），发到 EP6；一个包在飞时预提交下一个包，避免 IN token 时无数据。
- `SynthAsmFrame` 每填好半缓冲即 `udi_audio_capture_write(半缓冲, 256 帧)` 送入采集环形缓冲。
- 采样率 32000 / 16-bit / **单声道(mono, 1ch)**；`bmAttributes=0x05`（iso + **asynchronous**，无反馈端点），`bSynchAddress=0`；端点描述符为 9 字节（含 `bRefresh`/`bSynchAddress`）；合成器立体声在类内下混为 mono，每包 31/32/33 个 mono 样本（`wMaxPacketSize=66`）。

### M4 — 三合一复合：完成 ✅（直接以复合形式实现）
- 复合描述符 `class/composite/udi_composite_desc.c` 现含 6 接口 / 6 端点：
  - IF0 CDC Comm(EP3 IN) / IF1 CDC Data(EP1 IN,EP2 OUT)
  - IF2 MIDI AC / IF3 MIDI MS(EP4 IN,EP5 OUT)
  - IF4 Audio AC / IF5 Audio AS(EP6 IN iso)
- `udi_apis[6]` + 单一 `udc_config`；`USB_DEVICE_NB_INTERFACE=6`、`USB_DEVICE_MAX_EP=6`（UC3B 上限）。
- 编译通过，`Program Memory 229632 bytes (43.8%)`。

### 端点最终分配（EP1–EP6 用满）
| EP | 方向/类型 | 用途 |
|----|-----------|------|
| 1 | IN bulk | CDC 数据 TX |
| 2 | OUT bulk | CDC 数据 RX |
| 3 | IN interrupt | CDC notify |
| 4 | IN bulk | MIDI → host |
| 5 | OUT bulk | MIDI ← host |
| 6 | IN isochronous | Audio 采集（32/33 帧/包） |

### M5 — 实机验证（JTAGICE3 + Windows 10 22H2）：全部通过 ✅

烧录命令（AVR32 用 `atprogram`，`-i JTAG`）：
```
atprogram -t jtagice3 -i JTAG -d at32uc3b0512 program -e --verify -f Debug/music-box-avr32.elf
atprogram -t jtagice3 -i JTAG -d at32uc3b0512 reset
```

实测结果（VID_03EB&PID_2423，序列号 MBX0001，无任何 Error 设备）：

| 功能 | 接口 | 结果 |
|------|------|------|
| CDC 调试串口 | MI_00 | ✅ `USB 串行设备 (COM18)`，错误码 0 |
| USB-MIDI | MI_02 | ✅ winmm 枚举到 MIDI OUT / MIDI IN 各一个 “AVR32 WaveTable Synth” |
| Audio 采集 | MI_04 | ✅ `麦克风 (AVR32 WaveTable Synth)` 音频端点 OK |
| 复合设备 | — | ✅ USB Composite Device |

录音实测（ffmpeg dshow，请求原生格式）：**32000 Hz / mono / s16**，DC≈0，peak −40 dB、RMS −54 dB（非静音，有真实音频 → PC 直录链路端到端打通）。
> 共享模式下 WASAPI 会把 32k 单声道重采样成 44.1k 立体声；`-sample_rate 32000 -channels 1` 可拿到原生 32k 单声道。

### 实机才暴露、已修复的两个描述符 bug

1. **缺 IAD**：音频功能(IF4+IF5) 和 MIDI 功能(IF2+IF3) 原来只靠 AC-header 的 `baInterfaceNr` 归组。Windows 对 `bDeviceClass=0` 复合设备，凡跨多接口的功能都必须有 **IAD**。缺 IAD 时 MI_02/MI_04/MI_05 全部 `CM_PROB_FAILED_START (错误码 10)`。
   - 修复：各补一个 IAD `08 0B <firstIf> 02 01 <sub> 00 00`（MIDI sub=0x03，Audio sub=0x00）。音频随即正常，麦克风端点出现。

2. **MIDI MS 头 `wTotalLength` 与实际字节不符**：声明 `0x41(65)` 却只有 3 个 jack，实际仅 56 字节 → Windows 多读 9 字节读到下一个接口 → `STATUS_DEVICE_CONFIGURATION_ERROR (0xC0000182)`，MI_02 一直错误码 10。
   - 修复：改用 TinyUSB 规范 4-jack 拓扑（IN emb/ext + OUT emb/ext = 30 字节），使实际 `7+30+2×(9+4+1)=65=0x41` 与声明一致。MIDI 随即正常枚举。
   - 配置总长随修复变化：249 → 265（加两个 IAD）→ **274**（补齐 jack）；`udi_composite_len_check` 断言同步更新。

> 结论：CDC / MIDI(双向) / Audio(单声道 32k 采集) 三合一复合设备已在 Windows 10 上完整枚举并实测可用。
