# Flash 分区与内部 FLASHC 烧写（当前实现）

> 器件：AT32UC3B0512，512 KB Flash，页大小 **512 B**。
> 目标：把 WaveTableBank 从应用镜像里“劈”出来，放到固定的大块 Flash 区域，
> 通过 USB CDC 的 `X` 命令独立更新。内部 FLASHC 擦/写/校验已经实机验证。

## 1. 当前分区

```text
0x80000000 .. 0x80017FFF    96 KB    application
0x80018000 .. 0x800181FF    512 B    bank metadata (magic/version/len/crc)
0x80018200 .. 0x8007FDFF    ...      bank body (WTB1 image)
0x8007FE00 .. 0x8007FFFF    512 B    scratch page（FLASHC 自测/保留）
```

- 应用区从 0x80000000 开始（保留现有 `.reset`/`_trampoline` 布局）。
- Bank 区固定从 **0x80018000** 开始，到 Flash 末尾。
- Body 最大 `0x67C00 = 424,960 B`；当前合成 MusicBox ~58k v8 bank 为 **58,340 B**。
- metadata 最后写，上传中断时读成 EMPTY/静音。

### 应用区实际占用

移除 CDC 调试控制台（不再编译 `app_console.c`/`snprintf`）后，当前应用
Flash 结束在 **0x8000D524**（约 **53.3 KB**，含 8 KB `.reset` pad）：

| 部分 | 大小 |
|---|---:|
| `.reset` pad | 8,200 B |
| `.text` | 40,752 B |
| `.exception` | 512 B |
| `.rodata` | 4,332 B |
| `.data` | 564 B |

96 KB 应用区留出约 **43 KB** 给后续功能；链接器会因 `.bank` 固定在
0x80018200 而直接报 overlap，不会悄悄踩到 bank。

### 链接器 GC 现状

构建启用：

```text
-ffunction-sections
-fdata-sections
-Wl,--gc-sections
```

移除 `app_console.c` 的 `snprintf` 后，newlib 的 `_vfprintf_r`、`_dtoa_r`、
malloc/realloc/free 等约 17 KB 的 printf/malloc 簇已被 GC 掉；当前应用
不再需要 newlib-nano 或自带 minilibc。已确认未进入 ELF 的无用函数包括
`flashc_erase_all_pages`、`flashc_write_gp_fuse_byte`、`flashc_lock_region`、
`pvPortRealloc`、`udi_vendor` 等。

### Bootloader 计划

- 当前 `.reset` pad 8 KB 是应用从 0x80000000 启动所需的跳板；
  出厂 bootloader 已经被芯片擦除，所以暂时保留。
- 日后做自己的 bootloader 时，可以把应用链接到 0x80002000，
  由 bootloader 占用 0x80000000–0x80001FFF，届时这 8 KB 可以回收。

## 2. 链接器如何把 bank 放到固定地址

`bank_be.c` 的数组已改为：

```c
const uint8_t g_waveTableBank[]
    __attribute__((section(".bank"), aligned(4))) = { ... };
const uint32_t g_waveTableBankSize = 58340u;
const uint32_t g_waveTableBankCrc  = 0x8B489104u;
```

`bank_be.c` 由 WaveTableUtils 直接以 **大端** 生成，固件侧不再做字节序转换：

```bash
cd /mnt/C/Users/yuan/Desktop/WaveTableUtils
.venv-linux/bin/python WaveTableBankGenerator.py \
  --sf2 out/musicbox/SynthMusicBox.sf2 --preset "MusicBox ~58k" \
  --layout mcu32k --channel left --endian big \
  --c-symbol g_waveTableBank --c-section .bank \
  --c-size-symbol g_waveTableBankSize \
  --c-crc-symbol g_waveTableBankCrc \
  --outputDir out/musicbox_v8
cp out/musicbox_v8/WaveTableBankData.c \
   /mnt/C/Users/yuan/Desktop/music-box-avr32/music-box-avr32/src/storage/bank_be.c
```

链接时增加：

```text
-Wl,--section-start=.bank=0x80018200
```

构建会生成两个 hex：

- `music-box-avr32.hex`：完整镜像，包含 `.bank`（全量/出厂烧写）；
- `music-box-avr32-app.hex`：`objcopy -R .bank`，只写 app，日常更新不会擦除
  CDC 上传的 bank 和 metadata。

CMake 与 Atmel Studio 工程（`.cproj` 的 `LinkerFlags`）都已同步。
`bank_flash_body()` 直接返回 `g_waveTableBank`，所以 `--gc-sections`
不会把 bank 段丢掉；同时 `bank_flash_state()` 会检查它确实位于
`BANK_FLASH_BODY_ADDR`。

Map 中可确认：

```text
.bank   0x0000000080018200   0x0e3e4
        0x0000000080018200   g_waveTableBank
```

## 3. Bank 长度与完整性

布局与 PIC32 一致：

```text
0x80018000  512 B  metadata: magic 'WMB1', version, length, crc
0x80018200  ...    body: WaveTableBank.bin (WTB1)
```

`bank_flash_state()`：

1. 若 metadata 有效，检查 `length <= 0x67C00`、body CRC == metadata.crc，
   且 body 以合法 WTB1 头开始 -> `BANK_STATE_OK`；
2. 否则检查 body 是否等于编译进去的出厂 bank（`g_waveTableBankSize` +
   `g_waveTableBankCrc`）-> 这也兼容从旧布局迁移的首次启动；
3. metadata 有效但 body CRC 失败、且不是出厂 bank -> `CORRUPT`；
4. metadata 擦除且没有出厂 bank -> `EMPTY`。

当前实测：

```text
K -> bank state=1 len=58340
```

## 4. 内部 FLASHC 烧写研究

使用 ASF `flashc` 驱动（`src/ASF/avr32/drivers/flashc/`）：

- 页大小：`AVR32_FLASHC_PAGE_SIZE = 512`
- 页号：`(address - 0x80000000) / 512`
- 擦除一页：`flashc_erase_page(page, check)`
- 写入一段（自动处理页缓冲、擦除、写入、未对齐）：
  `flashc_memcpy(dst, src, nbytes, erase)`
- 错误状态：`flashc_is_lock_error()` / `flashc_is_programming_error()`

已经实现并验证 **自测**：

```c
bank_flash_self_test(&bad_offset)
```

流程：

1. 向 Bank 区最后一页（scratch）填充测试 pattern；
2. 擦除 scratch 页并确认读回 `0xFF`；
3. `flashc_memcpy(..., erase=true)` 写入 512 B pattern；
4. 读回逐字节比较；
5. 再次擦除 scratch，保持区域干净；
6. 返回 0 表示成功，负值表示擦除/写入/校验失败。

CDC 下载命令：

- `I`：`INFO size=<SPI bytes> count=<scores>`
- `X <len> <crc32>`：烧写内部 bank（`R` + payload -> `OK`）
- `W <addr> <len> <crc32>`：烧写外部 SPI Flash 曲谱库（预留）
- `K`：`bank state=<0|1|2> len=<bytes>`

`bank_flash_self_test()` 仍保留为函数级自测；之前实测 `rc=0`，覆盖
scratch 页擦除/写入/读回/再擦除。CDC 不再暴露 `B`/`F` 调试命令。

> 注意：Flash 擦/写会让 CPU 停顿，音频/USB 可能短暂卡顿。`X` 上传前会
> `PlayerStop()` 并等待音频任务停止；上传完成后 `SynthBankReload()`。

## 5. USB 上传实现

`app_download.c` 的 `X` 命令：

1. `PlayerStop()` + `g_flash_busy=1`，等待 20 ms；
2. `bank_flash_erase_meta()` 先失效 metadata；
3. `bank_flash_erase(0, len)` 擦除 body 页；
4. 回复 `R`，接收 payload；
5. 每 512 B 调用 `bank_flash_program()`；
6. 校验流 CRC、回读 CRC、WTB1 头；
7. `bank_flash_write_meta(len, crc)` 最后写 metadata；
8. `SynthBankReload()`，回复 `OK`。

主机脚本 `tools/upload_bank.py` 已经实机验证。外部 SPI Flash 曲谱库
使用 `W` 命令，当前 `I size=0` 表示芯片未焊接，`W` 返回 `ERR no-spi`。

## 6. 已验证

- `.bank` body 固定在 `0x80018200`，metadata 在 `0x80018000`，app 与 bank 不重叠。
- `K` -> `bank state=1 len=58340`；出厂合成 MusicBox v8 bank 可播放。
- `tools/upload_bank.py` 通过 CDC `X` 上传 58,340 B：`R` -> `OK` -> `K state=1`。
- 上传后 MIDI 播放/USB 录音正常。
- 外部 SPI Flash 未焊接时 `I size=0`、`W` 返回 `ERR no-spi`，不影响内部 bank。
