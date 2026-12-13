# USB Composite Device 描述符与 Audio Streaming 设计审计

## 1. 项目概况

当前设备实现了一个 USB Composite Device，集成了三个功能：

1. CDC ACM：用于 Debug 通信。
2. USB MIDI 1.0：用于 MIDI 数据收发。
3. USB Audio 1.0：用于麦克风音频采集（Device → Host）。

Audio Streaming 当前配置：

| 参数 | 配置 |
|---|---|
| USB 标准 | USB 2.0 Full-Speed |
| Audio Class | USB Audio Class 1.0 |
| 方向 | IN（设备向主机发送） |
| 采样格式 | PCM |
| 采样率 | 32 kHz |
| 声道数 | Mono |
| 位宽 | 16 bit |
| Subframe Size | 2 bytes |
| USB 帧间隔 | 1 ms |
| 理论音频数据量 | 64 bytes/ms |

当前设备时钟条件：

- 19.2 MHz 时钟独立提供。
- 音频采集来自 I2S。
- USB 时钟由 PLL 提供，USB Full-Speed 使用 48 MHz 时钟。
- I2S 采样时钟与 USB SOF 没有明确的同步关系。

因此，Audio Streaming 的核心问题是：**如何正确声明独立音频时钟，以及如何处理每个 USB 帧实际采集到的样本数量。**

---

## 2. USB Composite Device 接口布局

### 2.1 接口分配

当前设备包含 6 个 Interface：

| Interface | 功能 | 类型 |
|---|---|---|
| IF0 | CDC Communication | CDC ACM |
| IF1 | CDC Data | CDC ACM |
| IF2 | MIDI AudioControl | MIDI 1.0 |
| IF3 | MIDI Streaming | MIDI 1.0 |
| IF4 | AudioControl | USB Audio 1.0 |
| IF5 | AudioStreaming | USB Audio 1.0 |

`bNumInterfaces = 6` 是正确的。

注意：AudioStreaming 的 Alternate Setting 0 和 Alternate Setting 1 属于同一个 Interface，不会增加 Interface 数量。

### 2.2 IAD 分组

当前使用三个 Interface Association Descriptor：

| IAD | First Interface | Interface Count | 功能 |
|---|---:|---:|---|
| CDC IAD | 0 | 2 | CDC ACM |
| MIDI IAD | 2 | 2 | MIDI |
| Audio IAD | 4 | 2 | Audio |

这种分组方式符合 Composite Device 的组织思路。

IAD 应当出现在其关联的第一个 Interface Descriptor 之前，当前接口编号连续，布局合理。

### 2.3 Device Descriptor 的建议

当前 Device Descriptor：

```c
.bDeviceClass    = 0x00,
.bDeviceSubClass = 0x00,
.bDeviceProtocol = 0x00,
```

这种配置表示设备类信息由各个 Interface 自己声明，属于常见的 Composite Device 配置方式。

但是，如果希望更好地兼容 Windows 对 IAD 的识别，建议采用：

```c
.bDeviceClass    = 0xEF,
.bDeviceSubClass = 0x02,
.bDeviceProtocol = 0x01,
```

含义如下：

| 字段 | 值 | 含义 |
|---|---|---|
| bDeviceClass | 0xEF | Miscellaneous Device Class |
| bDeviceSubClass | 0x02 | Common Class |
| bDeviceProtocol | 0x01 | Interface Association Descriptor 使用 |

这是一种常见的 USB IAD Composite Device 声明方式。

建议在 Windows、Linux 和 macOS 上分别验证枚举结果，尤其检查 Windows 是否正确将 CDC、MIDI 和 Audio 识别为独立功能。

---

## 3. Configuration Descriptor 审计

当前 Configuration Descriptor：

```c
.bLength         = 9,
.bDescriptorType = USB_DT_CONFIG,
.wTotalLength    = 274,
.bNumInterfaces  = 6,
.bConfigurationValue = 1,
.iConfiguration  = 0,
.bmAttributes    = 0xC0,
.bMaxPower       = 0x32,
```

### 3.1 wTotalLength

当前总长度：

```c
wTotalLength = 274 = 0x0112
```

按照当前描述符结构，各部分长度如下：

| 部分 | 长度（bytes） |
|---|---:|
| Configuration Descriptor | 9 |
| CDC IAD | 8 |
| CDC IF0 | 35 |
| CDC IF1 | 23 |
| MIDI IAD | 8 |
| MIDI IF2 | 18 |
| MIDI IF3 | 74 |
| Audio IAD | 8 |
| Audio IF4 | 39 |
| Audio IF5 | 52 |
| **Total** | **274** |

因此：

```c
sizeof(udc_desc_fs_bytes) == 274
```

以及：

```c
wTotalLength == 274
```

两者相符。

建议继续保留编译期检查：

```c
_Static_assert(
    sizeof(udc_desc_fs_bytes) == 274,
    "USB configuration descriptor length mismatch"
);
```

### 3.2 bmAttributes

当前：

```c
.bmAttributes = 0xC0,
```

二进制：

```text
1100 0000
```

表示：

- D7 = 1：必须置位。
- D6 = 1：Self-powered。
- D5 = 0：不支持 Remote Wakeup。

这意味着设备声明自己是自供电设备。

如果实际硬件完全由 USB VBUS 供电，则不应声明为 Self-powered。需要根据实际供电拓扑确定该字段。

### 3.3 bMaxPower

当前：

```c
.bMaxPower = 0x32,
```

对于 USB 2.0 Full-Speed：

```text
0x32 × 2 mA = 100 mA
```

因此设备声明的最大总线供电电流为 100 mA。

---

## 4. CDC ACM 描述符审计

当前 CDC 使用：

- IF0：Communication Interface。
- IF1：Data Interface。
- EP3 IN：Interrupt Endpoint。
- EP2 OUT：Bulk Endpoint。
- EP1 IN：Bulk Endpoint。

端点布局：

| Endpoint | 地址 | 类型 | 方向 | Max Packet |
|---|---|---|---|---:|
| EP1 | 0x81 | Bulk | IN | 64 |
| EP2 | 0x02 | Bulk | OUT | 64 |
| EP3 | 0x83 | Interrupt | IN | 64 |

CDC Communication Interface 中包含：

- Header Functional Descriptor
- Call Management Functional Descriptor
- ACM Functional Descriptor
- Union Functional Descriptor
- Interrupt IN Endpoint

### 4.1 ACM Functional Descriptor

当前：

```c
.bmCapabilities = 0x02,
```

该值表示设备支持通过 `SET_LINE_CODING`、`GET_LINE_CODING` 和 `SET_CONTROL_LINE_STATE` 等请求提供相关 ACM 功能。

该字段当前配置合理，不需要为了修改而修改。

### 4.2 CDC Union Descriptor

当前 Union Descriptor：

```text
Master Interface = 0
Slave Interface  = 1
```

符合 CDC ACM 的接口关系：

```text
IF0: CDC Communication
 |
 +---- IF1: CDC Data
```

### 4.3 CDC 结论

当前 CDC ACM 的接口组织、Functional Descriptor 和 Endpoint 布局整体合理。

仍需在实际固件中验证：

- CDC 控制请求处理。
- Line Coding 更新。
- DTR/RTS 状态处理。
- Bulk IN/OUT 缓冲区管理。
- USB Reset 后端点重新初始化。

---

## 5. USB MIDI 1.0 描述符审计

当前 MIDI 使用：

- IF2：AudioControl Interface。
- IF3：MIDIStreaming Interface。
- EP5 OUT：MIDI OUT。
- EP4 IN：MIDI IN。

端点布局：

| Endpoint | 地址 | 类型 | 方向 | Max Packet |
|---|---|---|---|---:|
| EP4 | 0x84 | Bulk | IN | 64 |
| EP5 | 0x05 | Bulk | OUT | 64 |

### 5.1 MIDI Jack 拓扑

当前定义的 Jack：

| ID | 类型 | 说明 |
|---|---|---|
| 1 | Embedded IN Jack | 设备内部 MIDI 输入 |
| 2 | External IN Jack | 外部 MIDI 输入 |
| 3 | Embedded OUT Jack | 设备内部 MIDI 输出 |
| 4 | External OUT Jack | 外部 MIDI 输出 |

其中：

- Embedded IN Jack ID1 对应设备 MIDI 输入端。
- External IN Jack ID2 对应外部 MIDI 输入端。
- Embedded OUT Jack ID3 从 IN Jack ID2 接收数据。
- External OUT Jack ID4 从 IN Jack ID1 接收数据。

这里需要区分 Jack 的方向和 USB Endpoint 的方向。

MIDI Jack 的 IN/OUT 是相对于 MIDI Streaming Interface 而言，并不简单等同于 USB Endpoint 的 IN/OUT。

### 5.2 MIDI Streaming Header 的 wTotalLength 错误

当前描述符：

```c
0x07, 0x24, 0x01, 0x00, 0x01, 0x41, 0x00
```

其中：

```text
wTotalLength = 0x0041 = 65
```

这是当前描述符中一个明确需要修正的地方。

MIDI Streaming Header 的 `wTotalLength` 表示 MIDIStreaming Interface 下所有 Class-Specific Interface Descriptor 的总长度。

它不包括：

- Standard Interface Descriptor。
- Standard Endpoint Descriptor。
- Class-Specific Endpoint Descriptor。

当前 MIDI Jack 描述符长度：

| Descriptor | 长度 |
|---|---:|
| Embedded IN Jack | 6 |
| External IN Jack | 6 |
| Embedded OUT Jack | 9 |
| External OUT Jack | 9 |
| **Jack Descriptor Total** | **30** |

MIDI Streaming Header 自身长度：

```text
7 bytes
```

因此：

```text
wTotalLength = 7 + 30 = 37
```

十六进制：

```text
37 = 0x0025
```

建议修改为：

```c
0x07, 0x24, 0x01, 0x00, 0x01, 0x25, 0x00
```

当前的 65 bytes 实际上是整个 MIDIStreaming Interface 描述符块的长度，其中还包括 Standard Endpoint Descriptor 和 Class-Specific Endpoint Descriptor。

这很可能是把整个 Interface 描述符块的长度错误地填入了 MIDI Streaming Header。

另外，原代码注释中关于 Embedded Jack 数量的描述与实际描述符不一致，建议同步修改注释。

---

## 6. USB Audio 1.0 描述符审计

当前 Audio 功能：

```text
AudioControl Interface: IF4
AudioStreaming Interface: IF5
```

音频数据方向：

```text
Microphone → USB Host
```

### 6.1 AudioControl 拓扑

当前定义：

```text
Input Terminal ID 1
        |
        v
Output Terminal ID 2
        |
        v
USB Streaming Interface
```

其中：

| Terminal | ID | 类型 |
|---|---:|---|
| Input Terminal | 1 | Microphone |
| Output Terminal | 2 | USB Streaming |

Input Terminal：

```c
wTerminalType = 0x0201;
```

表示 Microphone。

Output Terminal：

```c
wTerminalType = 0x0101;
```

表示 USB Streaming。

Output Terminal 的 Source ID 指向 Input Terminal ID1。

当前 Terminal 拓扑合理。

### 6.2 AudioControl Header

AudioControl Header 中的 `wTotalLength` 应只统计 AudioControl Interface 下的 Class-Specific Interface Descriptor。

不应把 Standard Interface Descriptor、AudioStreaming Interface Descriptor 或 Endpoint Descriptor 算入其中。

当前 AudioControl 描述符长度为 30 bytes，内部结构相符。

### 6.3 AudioStreaming Alternate Setting

当前 IF5 有两个 Alternate Setting：

| Alternate Setting | 功能 |
|---|---|
| Alt 0 | 不启用音频数据 Endpoint |
| Alt 1 | 启用 Audio Isochronous IN Endpoint |

这是 USB Audio 1.0 常见的组织方式。

主机通常通过：

```text
SET_INTERFACE(IF5, Alt 0)
```

关闭音频流，通过：

```text
SET_INTERFACE(IF5, Alt 1)
```

启动音频流。

Alt 0 不应包含音频数据 Endpoint。

Alt 1 应包含完整的 AudioStreaming General、Format Type 和 Endpoint 描述符。

### 6.4 Audio Format Type

当前配置：

| 字段 | 值 |
|---|---|
| Format Type | Type I |
| Format | PCM |
| Channels | 1 |
| Subframe Size | 2 bytes |
| Bit Resolution | 16 bits |
| Sampling Frequency | 32000 Hz |

即：

```text
Mono PCM 16-bit / 32 kHz
```

每个音频采样点：

```text
2 bytes
```

每秒音频数据量：

```text
32000 × 2 = 64000 bytes/s
```

每个 USB Full-Speed 帧的理论数据量：

```text
64000 / 1000 = 64 bytes
```

因此，名义上每个 USB 帧发送：

```text
32 samples × 2 bytes = 64 bytes
```

---

## 7. Audio Endpoint 同步类型：核心问题

USB Audio 1.0 的 Isochronous Endpoint 可以声明不同的同步类型。

`bmAttributes` 中：

| Bits | 含义 |
|---|---|
| D1:D0 | Transfer Type |
| D3:D2 | Synchronization Type |
| D5:D4 | Usage Type |

其中 Synchronization Type：

| Bits D3:D2 | 类型 |
|---|---|
| 00 | No Synchronization |
| 01 | Asynchronous |
| 10 | Adaptive |
| 11 | Synchronous |

### 7.1 三种同步方式的区别

**Synchronous**

音频采样时钟与 USB SOF 同步。

设备采样时钟受到 USB 帧时钟的约束，长期平均采样率与 USB 帧时钟保持确定关系。

**Adaptive**

设备能够调整自己的采样速率，以适应 USB 数据传输时钟。

**Asynchronous**

音频采样时钟独立运行，不依赖 USB SOF。

设备根据实际采样时钟产生音频数据，USB Host 需要适应设备实际输出的数据速率。

### 7.2 当前硬件属于哪一种？

当前硬件：

```text
19.2 MHz clock
      |
      +---- I2S audio clock generation

PLL
 |
 +---- USB 48 MHz clock
          |
          +---- USB Full-Speed
```

I2S 采样时钟独立于 USB SOF。

因此：

**当前架构应该使用 Asynchronous Isochronous IN Endpoint。**

这里有一个重要区别：

USB 时钟和 I2S 时钟即使都来自同一颗外部晶振，也不一定意味着它们与 USB SOF 同步。

USB SOF 是主机控制的 1 ms 时间基准。

如果设备没有使用 SOF 对 I2S LRCLK 进行校准或锁相，那么不能仅凭两个时钟都来自 PLL 就声明为 Synchronous。

### 7.3 推荐 Endpoint Descriptor

建议使用：

```c
/* EP6 IN: Isochronous, Asynchronous, Mono PCM */
0x09,       /* bLength */
0x05,       /* bDescriptorType: ENDPOINT */
0x86,       /* bEndpointAddress: EP6 IN */
0x05,       /* bmAttributes */
0x42, 0x00, /* wMaxPacketSize = 66 */
0x01,       /* bInterval = 1 */
0x00,       /* bRefresh */
0x00        /* bSynchAddress */
```

其中：

```text
bmAttributes = 0x05
```

二进制：

```text
0000 0101
```

含义：

- Transfer Type = Isochronous。
- Synchronization Type = Asynchronous。
- Usage Type = Data Endpoint。

`wMaxPacketSize`：

```text
0x0042 = 66 bytes
```

`bInterval = 1`：

Full-Speed 下每 1 ms 传输一次。

### 7.4 为什么是 66 bytes，而不是 64 bytes？

64 bytes 是名义值：

```text
32 samples × 2 bytes = 64 bytes
```

但对于独立运行的 I2S 采样时钟，实际采样速率可能略高于 32 kHz。

例如：

```text
实际采样率 = 32003 samples/s
```

每秒实际产生 32003 个样本。

而 USB 每秒只有 1000 个 Full-Speed 帧。

因此平均每帧：

```text
32003 / 1000 = 32.003 samples/frame
```

不能永远发送 32 samples/frame，否则设备会逐渐积累未发送的音频样本。

因此某些帧需要发送 33 个样本：

```text
33 × 2 = 66 bytes
```

同样，如果实际采样率略低于 32 kHz，也可能出现某些帧只有 31 个样本：

```text
31 × 2 = 62 bytes
```

所以，推荐：

```c
wMaxPacketSize = 66;
```

它表示 Endpoint 每帧最多允许传输 66 bytes，并不意味着每帧都必须发送 66 bytes。

实际数据包长度应根据 I2S DMA 产生的实际样本数决定。

注意：66 bytes 是针对当前 32 kHz、Mono、16-bit、Full-Speed、独立时钟架构的设计容量。最终仍应结合真实 LRCLK 误差、时钟容差及 USB Audio 1.0 的包长规则验证。

### 7.5 为什么 Asynchronous IN 不需要 Feedback Endpoint？

当前设备是：

```text
Microphone → USB Host
```

也就是 Asynchronous IN。

设备向主机提供实际采样数据，主机通过观察每个 USB 帧实际收到的样本数来适应设备的采样速率。

对于这种 Asynchronous IN 采集设备，不需要像 Asynchronous OUT 那样专门提供 Feedback Endpoint。

Feedback Endpoint 主要用于：

```text
USB Host → Audio Device
```

即设备作为音频播放端时，主机需要知道设备实际消耗音频数据的速率，以便调整发送速率。

不要把 Asynchronous IN 和 Asynchronous OUT 的反馈机制混为一谈。

---

## 8. Audio Class-Specific Endpoint Descriptor

当前 Audio CS Endpoint Descriptor：

```c
0x07, 0x25, 0x01, 0x00, 0x00, 0x00, 0x00
```

字段：

| 字段 | 值 | 说明 |
|---|---:|---|
| bLength | 7 | Descriptor 长度 |
| bDescriptorType | 0x25 | CS_ENDPOINT |
| bDescriptorSubtype | 0x01 | EP_GENERAL |
| bmAttributes | 0 | 无额外属性 |
| bLockDelayUnits | 0 | 无锁定延迟单位 |
| wLockDelay | 0 | 无锁定延迟 |

当前使用的值可以保留。

---

## 9. I2S 与 USB 的数据通路设计

建议采用以下结构：

```text
                  I2S
                   |
                   v
             I2S RX DMA
                   |
                   v
             Audio Ring Buffer
                   |
                   |
             USB Packetizer
                   |
                   v
             EP6 IN Buffer
                   |
                   v
              USB Host
```

两个时钟域：

```text
I2S clock domain
        |
        v
    DMA Producer
        |
        v
    Ring Buffer
        |
        v
    USB Consumer
        ^
        |
    USB SOF domain
```

I2S DMA 负责持续采集，USB SOF 负责确定每个 USB 帧应该发送多少数据。

DMA Block Size 不需要与 USB Frame Size 相等。

例如：

- I2S DMA 每次采集 128 samples。
- USB 每 1 ms 发送约 32 samples。
- USB Packetizer 从 Ring Buffer 中读取所需样本。
- 两者通过 Ring Buffer 解耦。

### 9.1 SOF 驱动的数据包组装

维护一个累计采样计数器：

```c
static uint32_t last_sample_count;
```

每次 USB SOF 到来时，读取当前累计采样数：

```c
void usb_sof_callback(void)
{
    uint32_t current = audio_dma_total_samples();

    uint32_t samples =
        current - last_sample_count;

    last_sample_count = current;

    if (samples > AUDIO_MAX_SAMPLES_PER_FRAME) {
        audio_overrun_recovery();
        return;
    }

    if (samples == 0) {
        audio_underrun_recovery();
        return;
    }

    uint32_t bytes = samples * AUDIO_SAMPLE_SIZE;

    audio_ring_read(usb_packet_buffer, bytes);

    usb_iso_in_submit(usb_packet_buffer, bytes);
}
```

建议定义：

```c
#define AUDIO_SAMPLE_SIZE          2
#define AUDIO_MAX_SAMPLES_PER_FRAME 33
#define AUDIO_MAX_PACKET_SIZE       66
```

这是概念性伪代码，实际实现需要考虑 DMA 计数器更新、Ring Buffer 并发访问以及 USB Endpoint 提交时机。

### 9.2 一个重要的 USB 时序问题

不能简单假设：

```text
SOF Callback
    |
    v
组装当前帧数据
    |
    v
Host 立即发起 IN Token
```

USB Host 发起 Isochronous IN Token 时，设备必须已经准备好对应的数据。

因此实际固件需要考虑 UDC 的双缓冲机制、Endpoint 预提交机制，以及 SOF 回调相对于 IN Token 的执行顺序。

推荐的实现方式：

1. 在当前帧传输期间，准备下一帧的数据。
2. 使用独立的 USB Packet Buffer。
3. 确认 UDC 对 Isochronous IN Endpoint 的提交时序。
4. 不要直接将正在被 DMA 写入的内存区域交给 USB Endpoint。

### 9.3 DMA Ring Buffer 的职责

Ring Buffer 的生产者：

```text
I2S DMA
```

Ring Buffer 的消费者：

```text
USB Packetizer
```

需要维护：

- DMA 写入位置。
- USB 读取位置。
- 当前 Ring Buffer 占用量。
- Overrun 计数。
- Underrun 计数。

如果 I2S DMA 采集的是双声道数据，而 USB Audio 只声明 Mono，需要在 Packetizer 中完成声道选择：

```text
I2S Stereo DMA
       |
       v
   Left Channel
       |
       v
  Mono PCM 16-bit
       |
       v
   USB EP6 IN
```

不能直接将双声道 DMA 数据原样发送，否则实际数据格式与 USB 描述符不一致。

---

## 10. 建议增加的运行时诊断

建议通过 CDC ACM 输出 Audio Streaming 运行状态。

例如：

```text
Audio Rate:       32001.2 Hz
USB Frame Count:  100000
Packet 62B:       12
Packet 64B:       99870
Packet 66B:       118
Ring Buffer:      256 / 1024 samples
DMA Overrun:      0
USB Underrun:     0
```

重点观察：

| 指标 | 目的 |
|---|---|
| 实际 LRCLK | 确认 I2S 采样率 |
| 62/64/66 bytes 包数量 | 检查每帧样本数分布 |
| Ring Buffer 占用量 | 检查时钟偏差和缓冲区稳定性 |
| DMA Overrun | 检查采集端是否丢数据 |
| USB Underrun | 检查 USB 端是否缺少数据 |
| 长时间累计采样数 | 检查平均采样率 |

尤其要注意：

如果 Ring Buffer 占用量持续增长或持续下降，说明两个时钟域之间存在长期速率偏差，或者 Packetizer 的采样计数逻辑有问题。

---

## 11. UDI / USB Stack 固件层检查

描述符正确不代表固件一定能正确工作。

当前 ASF 风格的 UDI 接口注册顺序：

```text
cdc_comm
cdc_data
midi_ac
midi_ms
audio_ac
audio_as
```

对应 IF0 至 IF5，顺序上合理。

但还需要确认以下行为：

### 11.1 SET_INTERFACE

对于 AudioStreaming Interface：

- Alt 0：关闭 Isochronous IN Endpoint。
- Alt 1：启用 Isochronous IN Endpoint。
- 从 Alt 0 切换到 Alt 1：启动 I2S DMA 和音频数据通路。
- 从 Alt 1 切换到 Alt 0：停止或暂停音频流，并清理 Endpoint 状态。

### 11.2 USB Reset

USB Reset 后需要重新初始化：

- Endpoint 状态。
- Isochronous IN Buffer。
- Audio Streaming 状态。
- DMA 与 Ring Buffer 的读写位置。

### 11.3 Suspend / Resume

USB Suspend 后，设备可能需要停止音频采集或进入低功耗状态。

Resume 后需要确保：

- I2S 时钟正常。
- DMA 正常运行。
- Ring Buffer 状态有效。
- USB Endpoint 已恢复。
- 不会发送旧数据。

### 11.4 Isochronous Endpoint 的错误处理

Isochronous 传输没有像 Bulk 传输那样的重传机制。

因此：

- 不能依赖 USB 重传解决丢包。
- 需要及时检测 DMA Overrun。
- 需要检测 Endpoint 未及时准备数据。
- 需要避免 DMA 与 USB 同时访问同一个未保护的 Buffer。

---

## 12. 最终修改清单

### 必须修正

- [ ] MIDI Streaming Header 的 `wTotalLength` 从 `0x0041` 修改为 `0x0025`。
- [ ] 同步修正 MIDI Jack 相关代码注释。
- [ ] Audio Endpoint 根据独立 I2S 时钟架构改为 Asynchronous。
- [ ] Audio Endpoint 的 `wMaxPacketSize` 由 64 调整为 66。
- [ ] 确保每帧实际传输长度由真实样本数决定，而不是固定发送 66 bytes。

### 建议修改或验证

- [ ] 根据 Windows IAD 兼容性测试 Device Descriptor 是否需要使用 `EF/02/01`。
- [ ] 确认 `bmAttributes=0xC0` 与实际供电方式一致。
- [ ] 确认 Audio Mono Channel Configuration 是否需要采用 `0x0000`。
- [ ] 确认 AudioStreaming 的 `bDelay=16` 是否与实际延迟声明相符。
- [ ] 验证 USB UDI 对 SET_INTERFACE、Reset、Suspend 和 Resume 的处理。
- [ ] 验证 I2S LRCLK 实际频率。
- [ ] 验证 USB SOF 与 I2S 时钟之间的长期漂移。

---

## 13. 推荐的最终 Audio Endpoint 配置

建议将 Audio EP6 IN 改为：

```c
/* USB Audio 1.0
 * Full-Speed
 * Isochronous IN
 * Asynchronous
 * Mono PCM 16-bit / 32 kHz
 */

static const uint8_t audio_ep6_in_desc[] = {
    0x09,       // bLength
    0x05,       // bDescriptorType: ENDPOINT
    0x86,       // bEndpointAddress: EP6 IN
    0x05,       // bmAttributes: Isochronous + Asynchronous
    0x42, 0x00, // wMaxPacketSize: 66 bytes
    0x01,       // bInterval: 1 ms
    0x00,       // bRefresh
    0x00        // bSynchAddress
};
```

Packetizer：

```c
#define AUDIO_SAMPLE_RATE          32000
#define AUDIO_CHANNELS             1
#define AUDIO_BITS_PER_SAMPLE      16
#define AUDIO_SAMPLE_SIZE          2

#define AUDIO_MAX_SAMPLES_PER_FRAME 33
#define AUDIO_MAX_PACKET_SIZE       66
```

实际数据包：

| 每帧样本数 | USB 包长 |
|---:|---:|
| 31 | 62 bytes |
| 32 | 64 bytes |
| 33 | 66 bytes |

这些长度表示可能出现的包长，不代表每个设备都必须在运行中出现全部三种长度。实际分布取决于采样时钟误差和 SOF 的相位关系。

---

## 14. 参考规范

建议以以下规范作为最终实现依据：

1. **USB Device Class Definition for Audio Devices, Release 1.0**  
   重点阅读：
   - AudioControl Interface Descriptor。
   - AudioStreaming Interface Descriptor。
   - Type I Format Type Descriptor。
   - Isochronous Endpoint Descriptor。
   - Synchronization Type。
   - Class-Specific Endpoint Descriptor。

2. **USB Device Class Definition for MIDI Devices, Release 1.0**  
   重点阅读：
   - MIDI Adapter Interface。
   - MIDIStreaming Interface Descriptor。
   - MIDI IN/OUT Jack Descriptor。
   - Class-Specific Endpoint Descriptor。
   - `wTotalLength` 的定义。

3. **Universal Serial Bus Specification, Revision 2.0**  
   重点阅读：
   - Configuration Descriptor。
   - Interface Association Descriptor。
   - Isochronous Transfer。
   - Full-Speed Frame Timing。
   - Endpoint Descriptor。

4. **Apple TN3190 — USB Audio on Apple Platforms**  
   可用于进一步理解 USB Audio 异步时钟及主机适应机制。

---

## 15. 总结

当前 USB Composite Device 的整体接口组织是合理的：

```text
USB Composite Device
 |
 +-- CDC ACM
 |    +-- Communication IF0
 |    +-- Data IF1
 |
 +-- MIDI 1.0
 |    +-- AudioControl IF2
 |    +-- MIDIStreaming IF3
 |
 +-- Audio 1.0
      +-- AudioControl IF4
      +-- AudioStreaming IF5
           +-- Alt 0: No Streaming
           +-- Alt 1: Mono PCM 16-bit / 32 kHz
```

最明确的描述符问题是 MIDI Streaming Header 的 `wTotalLength` 错误。

Audio 方面，最重要的设计结论是：

**I2S 采样时钟独立于 USB SOF，因此当前麦克风采集端应采用 Asynchronous Isochronous IN。**

对应的 Endpoint 建议配置：

```text
EP6 IN
Isochronous
Asynchronous
Max Packet Size = 66 bytes
Interval = 1 ms
```

固件不能假设每个 USB 帧永远有 32 个音频样本，而应该通过 DMA 累计采样数和 Ring Buffer 动态决定每帧发送的样本数。

这才是独立音频时钟与 USB Full-Speed 传输之间比较稳健的解耦方式。