# Flash 分区与内部 FLASHC 烧写（当前实现）

> 器件：AT32UC3B0512，512 KB Flash，页大小 **512 B**。
> 目标：把 WaveTableBank 从应用镜像里“劈”出来，放到固定的大块 Flash 区域，
> 为后续 USB 独立更新 bank 做准备。当前**先不做 USB 上传**，只完成分区和
> 内部 FLASHC 擦/写/校验研究。

## 1. 当前分区

```text
0x80000000 .. 0x80017FFF    96 KB    application
0x80018000 .. 0x8007FFFF   416 KB    WaveTableBank region
  ...
  0x8007FE00 .. 0x8007FFFF   512 B    scratch page（自测/保留）
```

- 应用区从 0x80000000 开始（保留现有 `.reset`/`_trampoline` 布局）。
- Bank 区固定从 **0x80018000** 开始，到 Flash 末尾。
- Bank 区最后一页 **0x8007FE00** 预留给 FLASHC 自测，不存放 bank 数据；
  bank 镜像最大 `416 KB - 512 B = 425,472 B`。
- 当前 bank 只有 **30,676 B**，所以剩余空间非常大，未来可以直接放更大的 bank。

### 为什么是 96 KB 应用区

把 bank（原 30,676 B）从 `.rodata` 移出后，应用实际 Flash 结束位置约为
**0x80012588**（约 73.4 KB）。96 KB 应用区留下约 **22.6 KB** 给后续
USB 上传/校验代码；如果以后应用变大，链接器会因为 `.bank` 固定在
0x80018000 而直接报 overlap，不会悄悄踩到 bank。

如果只想最大化 bank，且当前不增加 USB 代码，可以进一步把应用区缩到
80–88 KB；目前选 96 KB 是为了给下一步 USB 上传留余量。

### 73.4 KB 里都是什么

应用 Flash 结束在 0x80012588，含：

| 部分 | 大小 | 说明 |
|---|---:|---|
| `.reset` pad | **8,200 B** | `trampoline_uc3.S` 的 `.org 0x2000` 填充，不是函数 |
| `.text` | 58,682 B | 代码 |
| `.exception` | 512 B | 异常向量表 |
| `.rodata` | 5,712 B | 字符串、表、`g_sspl_data`（2,236 B）等 |
| `.data` | 1,848 B | 初始化数据 |

其中 `.text` 的大头：

- newlib libc：约 **17 KB**
  （`_vfprintf_r` 8.1K、`_dtoa_r` 3.2K、`_malloc_r/_realloc_r/_free_r` 2.2K、
  `__sfvwrite_r` 0.7K、64 位除法等）
- ASF 驱动：约 **14 KB**（flashc 3.1K、usart 2.1K、gpio 1.0K、pm/sysclk 等）
- FreeRTOS：约 **11 KB**（tasks 5.9K、queue 2.8K、heap_4 0.9K、port 0.7K）
- Synth：约 **8.3 KB**（SynthCore 5.1K、`SynthRender_avr32.S` 2.8K）
- USB 栈：GC 后约 **7 KB**
- App/Score/Storage：约 **11 KB**（app_audio 1.8K、app_ui 1.3K、main 1.2K、
  Player 2.6K、BankFlash 0.9K 等）

Bank 本身 **30,676 B** 已经移出应用，不算在 73.4 KB 里。

### 链接器 GC 现状

构建已启用：

```text
-ffunction-sections
-fdata-sections
-Wl,--gc-sections
```

确认没有进 ELF 的无用函数包括：

```text
flashc_erase_all_pages
flashc_write_gp_fuse_byte
flashc_lock_region
pvPortRealloc
udi_vendor
spi_flash_erase_block
```

但 `snprintf` 会把 newlib 的 `_vfprintf_r` 拉进来；`_vfprintf_r` 内部仍包含
浮点格式化路径并引用 `_dtoa_r`，而 `_vfprintf_r` 又使用 malloc/realloc/free。
`--gc-sections` 只能按函数/数据段删，不能把 `_vfprintf_r` 内部未用的 `%f`
分支单独删掉，所以 libc 这一簇约 17 KB 被保留。

### 更精简 C 库的评估（暂不做）

- 工具链里**没有 newlib-nano**（只有 `libc.a`/`libm.a`），
  `gcc -print-file-name=libc_nano.a` 也不存在。
- picolibc 目前没有 AVR32 支持，移植成本高。
- 可行方案是“自带的 minilibc”：
  - 用 `-nostdlib` + `-lgcc`；
  - 自己实现 `memcpy/memmove/memset/memcmp/strlen/strcmp/strncmp/strcpy/strncpy/strchr`；
  - 把 `app_console.c` 里的 `snprintf` 换成小型整数/十六进制格式化器；
  - 预计可去掉 `_vfprintf_r`、`_dtoa_r`、`_malloc_r/_realloc_r/_free_r`、
    `__sfvwrite_r` 等，约 **14–15 KB Flash + 1 KB 左右 RAM**。
- **当前决定：不执行**。先保留 96 KB 应用区，避免同时改动 libc/link/console；
  等 USB 上传代码落地、应用尺寸稳定后再评估。上面的 minilibc 方案已经
  记录，后续可以直接照做。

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
```

链接时增加：

```text
-Wl,--section-start=.bank=0x80018000
```

CMake 与 Atmel Studio 工程（`.cproj` 的 `LinkerFlags`）都已同步。
`bank_flash_body()` 直接返回 `g_waveTableBank`，所以 `--gc-sections`
不会把 bank 段丢掉；同时 `bank_flash_state()` 会检查它确实位于
`BANK_FLASH_START`。

Map 中可确认：

```text
.bank   0x0000000080018000   0x77d4
        0x0000000080018000   g_waveTableBank
```

## 3. Bank 长度不再依赖编译期常量

`BankFlash.c` 现在从 v8 头/Zone 表计算 bank 长度：

```text
pcm_off = header_size + preset_count*8 + instrument_count*8 + zone_count*36
pcm_end = max(zone.sample_offset + (zone.sample_len + 1) * 2)
len     = align4(pcm_off + pcm_end + 2)
```

边界会检查 `pcm_off`、每个 zone 的 PCM 范围、总长度不超过
`BANK_FLASH_MAX_IMAGE`。这样以后 USB 写入一个更大的 bank 时，不需要
重新编译应用，也不需要额外的长度字段；`bank_flash_state(&len)` 直接
从 Flash 内容算出长度。

当前实测：

```text
BANK state=1 len=30676 start=0x80018000 size=425984
```

`state=1` 是 `BANK_STATE_OK`；长度与原来的 `g_waveTableBankSize`
（30,676）一致。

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

CDC 命令：

- `B`：打印 bank 状态、长度、起始地址、区域大小
- `F`：运行 FLASHC 自测

实测结果：

```text
BANK state=1 len=30676 start=0x80018000 size=425984
FLASH selftest rc=0 bad=0
```

说明内部 FLASHC 的擦除、写入、读回校验路径可用，且不会破坏 bank
（自测使用区域最后一页，bank 仍在 0x80018000 正常播放）。

> 注意：Flash 擦/写会让 CPU 停顿，音频/USB 可能短暂卡顿。后续做真正的
> USB 上传时，应在上传期间暂停音频引擎，并处理好 USB 控制传输/超时；
> 当前 `F` 只用于调试验证。

## 5. 后续 USB 上传的接口预留

下一步可以在此基础上增加：

```c
/* 把一段 bank 镜像写入固定区域；调用者负责提供完整、校验过的数据 */
int bank_flash_write_image(const void *src, uint32_t len);
```

实现上可以直接用 `flashc_memcpy((void *)BANK_FLASH_START, src, len, true)`，
然后 `memcmp` 校验；写入完成后再 `SynthBankReload()` 让合成器重新解析。
USB 层只需要把数据分块交给这个函数，不需要改 bank 的读取路径。

## 6. 已验证

- `.bank` 固定在 `0x80018000`，app 与 bank 不重叠。
- `bank_flash_state()` 计算长度 = 30,676，bank 正常播放。
- `F` 自测 `rc=0`，擦除/写入/校验通过。
- 自测后 bank 仍为 `state=1 len=30676`，录音正常。
