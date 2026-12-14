# USB CDC 下载协议（PIC32 兼容）

> 目标：CDC ACM 不再作为调试口，而是 **WaveTableBank / SSPL 下载口**。
> 调试信息走物理串口 USART1（1 Mbaud，`print_dbg`）。

## 1. 端口

| 项目 | 值 |
|---|---|
| USB VID:PID | `03EB:2423` |
| 接口 | CDC ACM 数据接口 IF1 |
| Linux 设备 | `usb-MusicBox_AVR32_WaveTable_Synth_MBX0001-if00`（通常是 `/dev/ttyACM0`） |
| 协议 | PIC32 `flash_task` 的 ASCII 命令行 + 原始 payload |
| CRC | CRC-32/ISO-HDLC，与 `zlib.crc32` 一致 |

调试串口在独立的 USB-UART（当前为 WCH `1a86:55db`，通常是 `/dev/ttyACM1`，
1 Mbaud），每秒输出 `cpu=...` 统计行。设备号会随枚举顺序变化，脚本优先用
`/dev/serial/by-id/` 路径。

日常 JTAG 更新请用 `tools/flash_fw.py --mode app`（app-only hex），
否则完整的 `music-box-avr32.hex` 会把 `.bank` 恢复成出厂镜像。

## 2. 命令

| 命令 | 作用 |
|---|---|
| `I` | `INFO size=<SPI flash 字节数> count=<曲谱数>\r\n` |
| `X <len> <crc32>` | 烧写内部 WaveTableBank |
| `W <addr> <len> <crc32>` | 烧写外部 SPI Flash 的曲谱库（预留，芯片装上后可用） |
| `K` | `bank state=<0 empty|1 ok|2 corrupt> len=<bytes>\r\n` |
| `P` / `S` | 播放 / 停止 |
| `N` / `B` / `T` | 下一首 / 上一首 / 播放暂停切换 |
| `A` | panic：停止播放 + 关闭所有 voice（MIDI 端口被占用时仍可用） |
| `F` | 注入一次测试故障：打印 `FAULT code=99`，WDT 复位，下次启动打印 `PREV FAULT` |
| `H` | 帮助 |

### `X <len> <crc32>`：内部 WaveTableBank

流程：

1. 设备停止播放，等待音频任务停止触碰 bank；
2. 擦除 metadata 页（先失效，保证中断的上传读成 EMPTY）；
3. 擦除 body 区域对应页；
4. 回复 `R\r\n`；
5. Host 发送恰好 `<len>` 字节；
6. 设备按 512 字节页写入内部 FLASHC，并计算 CRC；
7. 校验数据 CRC、回读 CRC、WTB1 头；
8. 写 metadata（magic/version/length/crc）；
9. 回复 `OK\r\n`，`SynthBankReload()` 让合成器使用新 bank。

失败回复：

```text
ERR range
ERR syntax
ERR erase-nvm
ERR program-nvm
ERR crc-data
ERR crc-flash
ERR bank
ERR timeout
```

### `W <addr> <len> <crc32>`：外部 SPI Flash 曲谱库

- 芯片未焊接时：`I` 返回 `size=0`，`W` 返回 `ERR no-spi`。
- 芯片装上后：擦除/写入/回读 CRC，成功回复 `OK`。
- 地址是 SPI Flash 偏移，默认 0（曲谱库从 0 开始）。

### `I` 示例

```text
I
INFO size=0 count=20
```

`size=0` 表示外部 SPI Flash 未检测到；此时内部 bank 仍可正常上传和使用。

## 3. 内部 Bank 布局

```text
0x80018000 .. 0x800181FF    512 B   metadata
0x80018200 .. 0x8007FDFF    ...     WaveTableBank body（WTB1）
0x8007FE00 .. 0x8007FFFF    512 B   scratch（FLASHC 自测）
```

- `BANK_FLASH_MAX_IMAGE = 0x67C00`（424,960 B）。
- metadata：

```c
struct {
    uint32_t magic;    /* 'WMB1'（AVR32 内存顺序 0x574D4231） */
    uint16_t version;  /* 1 */
    uint16_t rsvd;
    uint32_t length;
    uint32_t crc;
} bank_meta_t;
```

- metadata **最后写**。上传中断时 metadata 保持擦除，设备读为 EMPTY/静音。
- 编译进去的出厂 bank 通过 `g_waveTableBankSize + g_waveTableBankCrc` 识别；
  如果 metadata 被擦除但 body 与出厂 CRC 一致，仍可播放。
- 部分写入的 body 不会匹配出厂 CRC，因此不会被误认为有效 bank。

## 4. 外部 SPI Flash 接线（重要）

网络表确认，网标是**从 Flash 侧命名**的：

| Flash 引脚 | 网标 | AVR32 引脚 | 方向 |
|---|---|---|---|
| CS# / 1 | `SS2` | **PA16** | MCU 输出 |
| SO / 2 | `SDO2` | **PA14** | MCU 输入（MISO） |
| WP# / 3 | 3V3 | — | 写保护解除 |
| GND / 4 | GND | — | |
| SI / 5 | `SDI2` | **PA25** | MCU 输出（MOSI） |
| SCLK / 6 | `SCK2` | **PA15** | MCU 输出 |
| HOLD# / 7 | 3V3 | — | |
| VCC / 8 | 3V3 | — | |

**MISO/MOSI 没有搞反**：

- `SDO2` = Flash SO → PA14 = MISO 输入；
- `SDI2` = Flash SI → PA25 = MOSI 输出。

注意：AVR32 硬件 SPI0 的固定 MOSI 是 PA14、MISO 是 PA25，和板子的
Flash 网标正好相反，所以驱动必须 **GPIO bit-bang**（Mode 0，MSB first）。

### Panic / All Off

- MIDI CC120（All Sound Off）与 CC123（All Notes Off）都会触发硬 panic；
- CDC `A` 命令走下载口，不受 USB-MIDI 端口占用影响；
- `tools/panic.py` 发 CDC panic；`tools/play_midi.sh` 在正常结束、Ctrl-C 或 kill
  时自动调用它。

## 5. 主机工具

```bash
# 上传内部 bank
.venv-linux/bin/python tools/upload_bank.py WaveTableBank.bin

# 上传外部 SPI Flash 曲谱库（芯片装上后）
.venv-linux/bin/python tools/upload_sspl.py playlist.sspl

# 指定端口
.venv-linux/bin/python tools/upload_bank.py bank.bin --port /dev/ttyACM0
```

上传的必须是 **大端 v8 bank**（`WaveTableBank.bin`）。由 WaveTableUtils 直接生成，
固件不再转换：

```bash
cd /mnt/C/Users/yuan/Desktop/WaveTableUtils
.venv-linux/bin/python WaveTableBankGenerator.py \
  --sf2 out/musicbox/SynthMusicBox.sf2 --preset "MusicBox ~58k" \
  --layout mcu32k --channel left --endian big --outputDir out/musicbox_v8
# 上传 out/musicbox_v8/WaveTableBank.bin
```

`tools/mb_serial.py` 自动按 `03EB:2423` + CDC 数据接口（IF1）查找端口，
找不到时可用 `--port` 指定。调试口不参与下载协议。

## 6. 已验证

```text
I -> INFO size=0 count=20
X 58340 0x8B489104 -> R
payload -> OK
K -> bank state=1 len=58340
```

上传后 MIDI 播放/USB 录音正常；外部 SPI Flash 未焊接时 `W` 返回
`ERR no-spi`，不影响内部 bank。Round-3 用独立 `download_task` 重新验证过
58340 B 上传，`hwd=187`（384 words 栈），MIDI/音频不受影响。

## 7. 故障注入与回放

`F` 不会回 CDC 文本：故障处理会立即关中断并进入复位流程，USB 回复发不出去；
以 UART 的 `FAULT` 行为准。测试结果：

```text
FAULT code=99 where=cdc - watchdog reset
RC=00000008                 # WDT reset
PREV FAULT code=99 where=cdc - watchdog reset
```

故障记录写在 SRAM `0x00016F00`（主栈 `0x17000` 下方），带 magic + 反码；
WDT 约 4.5 s 后复位。启动时 `mb_fault_report_boot()` 打印上次故障并清 magic，
正常启动没有 `PREV` 行。真实断言/栈溢出/内存失败也会走同一路径。
