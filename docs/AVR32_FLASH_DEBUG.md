# AVR32（AT32UC3B0512）烧写与调试

本文记录本项目使用 **JTAGICE3** 对 **AT32UC3B0512** 进行烧写、擦除、校验和在线调试的方法，以及 `pymcuprog`/`pyedbglib` fork 中 AVR32 支持的实现要点。

## 1. 两条工具链

| 工具 | 用途 | 设备名 | 状态 |
|---|---|---|---|
| `atprogram`（Atmel Studio 7） | 官方烧写/校验/复位 | `AT32UC3B0512` | 已验证，作为对照基准 |
| `pymcuprog` fork | 烧写、擦除、校验、user page、在线调试、GDB server | `at32uc3b0512` | 已实现并实机验证 |

两个工具**不能同时**访问同一个 JTAGICE3；执行前确保另一个工具已退出。

## 2. 环境准备

仓库内已经放了两份 fork：

```
pyedbglib-fork/      # AVR32 协议修正（READ version 1、SAB、OCD、set_bytes）
pymcuprog-fork/      # AVR32 NVM provider + 调试 CLI
```

### 2.1 直接用 PYTHONPATH（不修改 venv）

```powershell
$env:PYTHONPATH = "C:\Users\yuan\Desktop\music-box-avr32\pyedbglib-fork;C:\Users\yuan\Desktop\music-box-avr32\pymcuprog-fork"
$py = ".venv\Scripts\python.exe"
```

之后用下面的方式调用 pymcuprog 主程序：

```powershell
& $py -c "import sys; from pymcuprog.pymcuprog import main; sys.exit(main())" <参数>
```

### 2.2 可选：以 editable 方式安装，让 `pymcuprog.exe` 也用 fork

```powershell
.venv\Scripts\pip install -e pyedbglib-fork -e pymcuprog-fork
```

安装后可以直接使用 `.venv\Scripts\pymcuprog.exe`。

## 3. 烧写（pymcuprog fork）

### 3.1 连接与识别

```powershell
# ping：读取 JTAG ID（本板为 0x3205003F）
& $py -c "import sys; from pymcuprog.pymcuprog import main; sys.exit(main())" `
    ping -t jtagice3 -d at32uc3b0512
```

### 3.2 读 flash

```powershell
& $py -c "import sys; from pymcuprog.pymcuprog import main; sys.exit(main())" `
    read -t jtagice3 -d at32uc3b0512 -m flash -o 0 -b 64
```

### 3.3 芯片擦除

```powershell
& $py -c "import sys; from pymcuprog.pymcuprog import main; sys.exit(main())" `
    erase -t jtagice3 -d at32uc3b0512
```

### 3.4 烧写 hex / 校验 / 复位

推荐用项目脚本，按是否保留 WaveTableBank 选择模式：

```bash
# 应用更新：只写 app，保留 CDC 上传的 bank/metadata
.venv-linux/bin/python tools/flash_fw.py --mode app

# 全量/出厂：app + 编译进去的 .bank
.venv-linux/bin/python tools/flash_fw.py --mode full
```

对应的镜像：

- `build_linux_cmake/music-box-avr32-app.hex`：`objcopy -R .bank`，最高地址在
  `0x8000E...`，不碰 `0x80018000` 之后的 bank/metadata；
- `build_linux_cmake/music-box-avr32.hex`：完整镜像，包含 `.bank`（从
  `0x80018200` 开始）。

手工命令：

```powershell
& $py -c "import sys; from pymcuprog.pymcuprog import main; sys.exit(main())" `
    write -t jtagice3 -d at32uc3b0512 -f build_cmake\music-box-avr32-app.hex --verify

& $py -c "import sys; from pymcuprog.pymcuprog import main; sys.exit(main())" `
    verify -t jtagice3 -d at32uc3b0512 -f build_cmake\music-box-avr32-app.hex

& $py -c "import sys; from pymcuprog.pymcuprog import main; sys.exit(main())" `
    reset -t jtagice3 -d at32uc3b0512
```

说明：

- `write -f *.hex` 不需要先手动擦除；每页在写入前会自动擦除。
- `--erase` 会在写入前先做一次芯片擦除。
- **不要用完整的 `music-box-avr32.hex` 做日常应用更新**：它会把 `.bank` 恢复成
  出厂嵌进去的镜像，覆盖 CDC 上传的钢琴/MusicBox 等音色。
- 默认 JTAG 时钟为 8 MHz（固件参数单位是 kHz，代码默认 8000）。需要更稳时可加 `-c 1M`。

### 3.5 User page（512 字节）

User page 在芯片擦除时**保留**，独立于主 flash。

```powershell
# 写入完整 512 字节并校验
& $py -c "import sys; from pymcuprog.pymcuprog import main; sys.exit(main())" `
    write -t jtagice3 -d at32uc3b0512 -m user_page -o 0 -f up512.bin --verify

# 读取
& $py -c "import sys; from pymcuprog.pymcuprog import main; sys.exit(main())" `
    read -t jtagice3 -d at32uc3b0512 -m user_page -o 0 -b 32

# 仅擦除 user page
& $py -c "import sys; from pymcuprog.pymcuprog import main; sys.exit(main())" `
    erase -t jtagice3 -d at32uc3b0512 -m user_page
```

User page 写入会**擦除并重写整个 512 字节页**；使用 `-o` 做部分写入时，provider 会先读回原页、覆盖指定字节，再整页写回。

### 3.6 段擦除（调试 CLI）

```powershell
& $py -m pymcuprog.avr32debug -e "erase_section 0x8007FE00 1"
```

固件里的 `AVR32_CMD_ERASE_SECTION` 在本板固件上返回 `INVALID_MEMTYPE` / `FLASHREADY_TIMEOUT`，因此 provider 改为逐个页面执行 FLASHC 的 `EP`（Erase Page）命令。

## 4. 在线调试（pymcuprog fork）

调试 CLI 位于 fork 的 `pymcuprog/avr32debug.py`，支持交互式和单命令/脚本模式。

### 4.1 启动

```powershell
# 交互式
& $py -m pymcuprog.avr32debug

# 单条命令
& $py -m pymcuprog.avr32debug info

# 一条会话内执行多条命令
& $py -m pymcuprog.avr32debug -e "halt; regs; status"
```

常用选项：

| 选项 | 默认 | 说明 |
|---|---|---|
| `-t/--tool` | `jtagice3` | 调试器 |
| `-d/--device` | `at32uc3b0512` | 器件名 |
| `-c/--clk` | `1M` | JTAG 时钟。**调试建议 1 MHz** |
| `-i/--interface` | `jtag` | 物理接口 |
| `-s/--serialnumber` | 无 | 多台调试器时指定序列号 |
| `-e/--exec` | 无 | 分号分隔的命令序列，在同一个会话中执行 |

### 4.2 命令表

| 命令 | 作用 |
|---|---|
| `info` | 显示 JTAG ID、PC、SP、LR、RAR_DBG、DS |
| `halt` | 暂停 CPU（优先不复位；失败时回退到复位进入） |
| `run` | 继续运行 |
| `step [n]` | 单步 n 次，打印 PC |
| `reset` | 复位目标 |
| `status` | 显示 DS、PC、DPC |
| `regs` | 显示 r0–r15（r13=SP，r14=LR，r15=PC）及 RAR_EX/RSR_EX |
| `reg get <n>` / `reg set <n> <value>` | 读/写单个寄存器 |
| `sysreg get <n>` / `sysreg set <n> <value>` | 读/写系统寄存器 |
| `mem read <addr> <len>` | 按 32 位块读取内存并 hexdump |
| `mem write <addr> <hexbytes...>` | 按 32 位块写内存（长度必须是 4 的倍数；字节默认按十六进制解析） |
| `bp list` / `bp set <addr> [slot]` / `bp clear <slot|all>` | 6 个 PC 硬件断点 |
| `dbp list` / `dbp set <addr> [value|none] [slot] [read|write|any]` / `dbp clear <slot|all>` | 2 个数据断点 |
| `continue [timeout]` | 继续运行并等待断点/单步命中 |
| `userpage read <file>` / `userpage write <file>` | 读写 512 字节 user page |
| `fuses` | 显示 FGPFRHI/FGPFRLO、LOCK、EPFL、BOOTPROT |
| `fuses write <bit> yes` / `fuses erase <bit> yes` | 写/擦单个 fuse 位（需显式 `yes`，有风险） |
| `fuses pgpfb <byte> <value> yes` | 编程一个 fuse 字节 |
| `fuses eraseall yes` | 擦除所有通用 fuse（危险） |
| `erase_section <addr> <pages>` | 逐页擦除 flash |
| `quit` / `exit` / Ctrl-D | 退出 |

### 4.3 典型调试流程

```text
avr32> halt
Halted. PC=0x800080C6
DS=0x05000020 DBS=1 HWB=0 SWB=0 SSS=0 BP=0x00

avr32> regs
r0  = 0xFF0000FF
...
r13 = 0x00009444 (SP)
r14 = 0xDEADBEEF (LR)
r15 = 0x800080C6 (PC)

avr32> bp set 0x800080f4
bp0 = 0x800080F4

avr32> continue 3
Breakpoint hit: PC=0x800080F4
DS=0x01000124 DBS=1 HWB=1 SWB=0 SSS=0 BP=0x01

avr32> step
PC=0x800080F8

avr32> bp clear all
avr32> run
```

数据断点示例（监视当前构建 `xTickCount` 的写访问）：

```text
avr32> halt
avr32> dbp set 0x38ec none 0 write
dbp0 = 0x000038EC value=any access=write
avr32> continue 3
Breakpoint hit: PC=0x8000810A
DS=0x01004024 DBS=1 HWB=1 SWB=0 SSS=0 BP=0x40
```

> **地址随构建变化**：上面的地址来自当前 `build_cmake/music-box-avr32.elf`（`xTaskIncrementTick=0x800080F4`、`xTickCount=0x38EC`），固件重新编译后会变。请使用与板上 hex 同一次构建的 ELF 查询符号：
>
> ```powershell
> avr32-nm -n build_cmake/music-box-avr32.elf | findstr xTaskIncrementTick xTickCount
> ```
>
> GDB 可以直接用符号名（`break xTaskIncrementTick`），不需要手写地址。

### 4.4 常用系统寄存器

| 编号 | 名称 |
|---:|---|
| 0 | SR |
| 40 | RSR_EX |
| 48 | RSR_DBG |
| 72 | RAR_EX |
| 80 | RAR_DBG |

异常现场的权威地址是 `RAR_EX`（sysreg 72），状态是 `RSR_EX`（sysreg 40）。

### 4.5 GDB server（实验性）

`pymcuprog/gdbserver.py` 把 AVR32 后端实现成标准 GDB Remote Serial Protocol（RSP）server。Atmel 并没有独立的 `avr32-gdbserver.exe`（它的 server 在 Atmel Studio 的 DLL 里），所以这个脚本可以直接配合 Atmel `avr32-gdb` 或 Linux 上开源的 `avr32-elf-gdb`。

启动（默认 `127.0.0.1:3333`，`--once` 只服务一个连接后退出）：

```powershell
$env:PYTHONPATH = "C:\Users\yuan\Desktop\music-box-avr32\pyedbglib-fork;C:\Users\yuan\Desktop\music-box-avr32\pymcuprog-fork"
& $py -m pymcuprog.gdbserver -t jtagice3 -d at32uc3b0512 --port 3333 -v
& $py -m pymcuprog.gdbserver -t jtagice3 -d at32uc3b0512 --port 3333 --once
```

GDB 端（ELF 必须与板上 hex 同一次构建）：

```gdb
file build_cmake/music-box-avr32.elf
set architecture avr32:uc
target remote 127.0.0.1:3333

info registers
x/8wx 0x80000000
break main
break xTaskIncrementTick
continue
stepi
watch xTickCount
set $pc = (unsigned int)xTaskIncrementTick
detach
```

支持：

- `g/G`、`p/P`：r0–r12、sp、lr、pc（16×4，big-endian）。PC 对应调试返回地址 `RAR_DBG`，写 PC 时同时更新 `RAR_DBG`。
- `m/M/X`：flash、RAM、user page 读；**只有 RAM 可写**。GDB `load` 不会编程 flash，烧写请继续用 `pymcuprog write`。
- `Z0/Z1` 映射到 6 个 PC 硬件断点；`Z2/Z3/Z4` 映射到 2 个数据断点（写/读/访问）。
- `c/s/vCont`、Ctrl-C（回 `S02`）、`?`、`qSupported`、`qOffsets`、`qC`、`Hg/Hc`、`D`、`k`、`vCont?`。
- 单线程（`qfThreadInfo` 返回 1 个线程）；`detach` 后 server 按 `--once` 退出。
- 不广告 `qXfer:memory-map`/`qXfer:features`：常用 Atmel `avr32-gdb` 编译时关闭了 XML，内置 16 寄存器布局已经够用。

限制：

- 没有软件断点；6 个硬件 PC 断点用尽后 `Z0` 返回错误。没有 RTOS/线程感知、semihosting、trace/Nexus。
- 同一时间只允许一个 GDB 连接，且不能与 `atprogram`/`pymcuprog` 同时占用 JTAGICE3。
- `detach`/`k`/`--once` 结束时会复位目标。
- 目标地址/符号必须来自与已烧写 hex 匹配的 ELF；固件重编后地址会变。

Linux：

- 安装 `libhidapi-hidraw0`、`libusb-1.0-0`，并加 udev 规则：
  `SUBSYSTEM=="usb", ATTRS{idVendor}=="03eb", ATTRS{idProduct}=="2140", MODE="0666"`。
- **不要复用仓库里的 Windows `.venv`**，Linux 下新建自己的虚拟环境：

  ```bash
  python3 -m venv .venv-linux
  .venv-linux/bin/pip install appdirs pyusb hidapi intelhex pyyaml pyserial
  ```

  然后：

  ```bash
  PYTHONPATH=pyedbglib-fork:pymcuprog-fork \
    .venv-linux/bin/python -m pymcuprog.avr32debug \
    -t jtagice3 -d at32uc3b0512 -c 1M -e "info; halt; regs; run"
  ```

- 用 `embecosm/avr32-binutils-gdb` 的 `avr32-gdb-6.7` 分支构建的 `avr32-elf-gdb`
  （本工具链自带 `avr32-gdb` 即可）；GDB 命令与上面相同。
- **Linux 已实机验证**（2026-12）：`avr32debug` 的 `info/halt/regs/status/run/mem read/mem write`、
  GDB server 的 `target remote`、`info registers`、`p/x`、`x`、`break`、`stepi`、
  `set $rN`、`set {char/short/int}`、`watch`、`Ctrl-C`、`detach` 全部通过。
  `set target-async on` 不被该 GDB 支持；要中断 `continue` 可对 GDB 进程发 SIGINT。

## 5. 实现要点（供维护者参考）

### 5.1 AVR32GENERIC 协议

- 命令处理器：`0x13`
- `READ` 使用 **命令版本 1**（`AVR32_QUERY_COMMAND_VERSIONS` 实测为 `15:01`；官方表 6-13 写版本 0 是文档滞后）
- `WRITE` 使用命令版本 0；READ/WRITE 的 `Bytes` 字段都是 **4 字节**（官方表 6-13/6-14）
- SAB 地址空间：
  - `0x1`：OCD 寄存器（地址 = `0x1_00000000 + reg_index * 4`）
  - `0x5`：HSB 存储空间（Flash `0x80000000`、SRAM `0x00000000`、User page `0x80800000`、FLASHC `0xFFFE1400`）
- 主要 memtype：
  - `0x83` BLOCK：按 32 位块访问 SAB；**协议传输的是 32 位小端字**，而目标内存/ELF/hex 是**大端**，所以每 4 字节需要反转
  - `0x91` SYSREG：系统寄存器，little-endian
  - `0x92` REGFILE：完整寄存器文件（64 字节，r0..r15；r13=SP、r14=LR、r15=PC）
  - `0x94` FUSES：DS50002630A 的 memtype 表没有列出，但本工具的 `QUERY_WRITE_METYPES` 确实返回它（写支持）；当前 provider 未使用

> 字节序提示：`read_memory()` 返回的是**目标内存顺序**（AVR32 大端）。把 4 字节解释成 32 位整数时用 `int.from_bytes(data, 'big')`；寄存器、系统寄存器、OCD 寄存器则按 little-endian 解释。

### 5.2 FLASHC 页编程

FLASHC 基址 `0xFFFE1400`：

| 偏移 | 寄存器 |
|---:|---|
| `+0x00` | FCR（中断/状态控制） |
| `+0x04` | FCMD（命令） |
| `+0x08` | FSR（状态） |
| `+0x0C` | FGPFRHI |
| `+0x10` | FGPFRLO |

FCMD：`KEY=0xA5<<24`，`PAGEN` 在 bits 23:8，`CMD` 在 bits 5:0。

| 命令 | 值 |
|---|---:|
| Write Page (WP) | `0x01` |
| Erase Page (EP) | `0x02` |
| Clear Page Buffer (CPB) | `0x03` |
| Write General-Purpose Fuse Bit (WGPB) | `0x07` |
| Erase General-Purpose Fuse Bit (EGPB) | `0x08` |
| Program GP Fuse Byte (PGPFB) | `0x0A` |
| Erase All GP Fuses (EAGPF) | `0x0B` |
| Write User Page (WUP) | `0x0D` |
| Erase User Page (EUP) | `0x0E` |

FSR：`FRDY=bit0`，`LOCKE=bit1`，`PROGE=bit2`。

Flash 页写入顺序（每页 512 字节）：

```text
CPB -> EP(page) -> 写 512B 到 0x80000000 + page*512（2 x 256B）-> WP(page) -> 轮询 FSR.FRDY
```

User page 写入顺序：

```text
CPB -> EUP -> 写 512B 到 0x80800000 -> WUP -> 轮询 FSR.FRDY
```

芯片擦除：

```text
halt -> AVR32_CMD_ERASE -> 等待约 0.75 s -> resume
```

### 5.3 OCD / 调试

OCD 寄存器（通过 SAB 空间 `0x1`）：

| 索引 | 寄存器 |
|---:|---|
| 2 | DC（Development Control） |
| 4 | DS（Development Status） |
| 22–27 | BWC0A/B … BWC2A/B（6 个 PC 断点控制） |
| 28–29 | BWC3A/3B（2 个数据断点控制） |
| 30–35 | BWA0A/B … BWA2A/B（PC 断点地址） |
| 36–37 | BWA3A/3B（数据断点地址） |
| 38–39 | BWD3A/3B（数据断点数据） |
| 64 | NXCFG |
| 65 | DINST（Debug Instruction） |
| 66 | DPC（Debug Program Counter） |
| 68/69/70/72 | DCCPU/DCEMU/DCSR/DCCR |

进入调试模式：

```text
SET session RUN_LED=1
RESET 0x1F
RESET 0x07
DC = DBE|DBR (0x3000)
RESET 0x00
轮询 DS.DBS
```

不复位暂停（`halt` 优先路径）：直接写 `DC |= DBE|DBR`，轮询 `DS.DBS`；失败时回退到上面的复位进入序列。

恢复运行：

```text
DC |= IFM; DC &= ~(DBR|SS)
写 DINST = 0xD623 (retd)
```

`IFM` 防止在断点指令处立即再次触发。单步使用 `AVR32_CMD_STEP`。

PC 断点：`BWC.BWE=01`（bits 31:30），地址写入 `BWA`。数据断点：`BWE=01`、`BRW` 选择读/写/任意、`BWO=10`（地址）或 `11`（地址+数据）、可选 `BME` 掩码和 `SIZE`。

Monitor Mode 说明：若 `DC.MM=1`，CPU 会进入 Monitor Mode 而不是 OCD Mode，表现为 `DS=0x04000000`（DBA=1、DBS=0）。**DC 不会被普通系统复位清除**；恢复方法是复位后再写 `DC=0x3000`（清除 MM）。`halt_cpu()` 检测到 `DC.MM=1` 时会直接走复位进入序列。

### 5.4 SAB 与地址

- Flash 读/写使用 **CPU 地址** `0x80000000 + offset`，不是 flash 偏移。
- User page 使用 `0x80800000`。
- SRAM 使用 `0x00000000 + offset`。
- FLASHC 寄存器使用 `0xFFFE1400 + offset`。
- OCD 寄存器使用 SAB 空间 `0x1`。

### 5.5 与 EDBG 官方协议（DS50002630A）核对

官方文档：`docs/edbg.pdf`（EDBG-based Tools Protocols，DS50002630A，2017）。
JTAGICE3 的 USB PID 是 `0x2140`，FW 3.x 起才实现本文协议；本项目使用 `HANDLER_AVR32_GENERIC = 0x13`。

| 项目 | 官方协议 | 当前实现 |
|---|---|---|
| 会话 | `CMD_HOUSEKEEPING_START_SESSION` 必须在 Activate Physical 前调用 | `Backend.connect_to_tool()` 调用 housekeeping `start_session()`；`Programmer.start()` 再 activate physical |
| 结束/复位 | `CMD_HOUSEKEEPING_END_SESSION` 的 `Reset=1` 复位工具并让 USB 重新枚举 | `Backend.reboot_tool()` 使用 `Reset=1`；`disconnect_from_tool()` 使用 `Reset=0` |
| HID 封装 | AVR_CMD/RSP 按 `REPORT_SIZE` 分片；4 字节头；FragmentInfo 的 total 是 4-bit（1..15） | `AvrCommand` 使用 `ep_size - 4`；修复了整倍数时多发一个空包的问题；超过 15 包直接拒绝 |
| 块上限 | `AVR32_USB_MAX_READ/WRITE` 的值为 `2^value` | `setup_prog_session()` 查询这两个参数，BLOCK 读写按它分块，上限 1 KiB |
| READ/WRITE | 表 6-13/6-14 写命令版本 0；`Bytes` 4 字节；DATA v1 带 status | 查询实测 `15:01`（READ v1），WRITE v0；`Bytes` 用 4 字节 |
| 内存类型 | BLOCK `n*4`、SYSREG 4B、REGFILE 64B、SAB 4B；INTERNAL_FLASH/USER_PAGE 只写、整页 | 一致；读 memtype 列表只有 `80..85,91,92`，写列表含 `90,91,92,93,94`；内置 FLASH/USER_PAGE 在本板返回 `ILLEGAL_STATE`，改用 FLASHC 手动页编程 |
| 地址/字节序 | AVR32GENERIC 小端；UC3 目标内存大端；SAB 地址 5 字节 | `_pack_sab()` 小端 5 字节；BLOCK 每 32 位字反转 |
| 时钟/复位域 | JTAG clock 单位 kHz；UC3A/B reset domains 通常 5 | 一致（Hz 换算成 kHz，默认 5） |

说明：

- **READ 版本**：`AVR32_QUERY_COMMAND_VERSIONS` 实测 pairs 为 `00:00 ... 15:01 ...`，即工具明确支持 READ 命令版本 1；官方表 6-13 的 Version 0 是文档滞后。`avr32debug info` 会打印这份原始版本表。
- **`0x94 FUSES`** 不在 DS50002630A 的 memtype 表中，但工具 `QUERY_WRITE_METYPES` 返回它；当前 provider 未使用。fuse 读写走 FLASHC 的 FGPFRHI/LO、WGPB/EGPB/PGPFB/EAGPF。
- **4 KiB 单次 BLOCK 传输**：实测工具报告 `AVR32_USB_MAX_READ/WRITE = 1024`（2^10），所以 4 KiB 必须拆成 4 次；provider 读写约 58/56 ms，经 GDB server 4 KiB 读/写约 80/58 ms，不再卡死。当前上限取 `min(2^value, 1 KiB)`。
- HID 写端点仍可用时，可用 `END_SESSION(Reset=1)` 让工具重新枚举；仓库提供了 `tools/jtagice3_reset.py`（已实测有效）。写端点已 stall（`hid.write` 返回 -1）时，软件命令发不进去，只能做 USB 级别的重新枚举。

## 6. 与 atprogram 的差异 / 对照

| 项目 | atprogram | pymcuprog fork |
|---|---|---|
| 设备名 | `AT32UC3B0512` | `at32uc3b0512` |
| 接口参数 | `-i JTAG` | `-i jtag` |
| 时钟 | `-cl 1mhz` | `-c 1M`（内部换算为 kHz） |
| hex 烧写 | `program -f file.hex` | `write -f file.hex --verify` |
| 校验 | `verify -f file.elf` | `verify -f file.hex` |
| user page | `-us` / `-up` | `-m user_page` |
| 在线调试 | 无 CLI GDB；依赖 TCF/IDE | `python -m pymcuprog.avr32debug`；实验性 GDB server（4.5） |
| 断点 | IDE | 6 个 PC + 2 个数据硬件断点；GDB `Z0-Z4` 映射到同样的硬件断点 |

## 7. 已验证项目

- `ping` 读取 JTAG ID：`0x3205003F`
- 读 flash 首字：`E0 8F 10 00`
- 芯片擦除后读回：全 `FF`
- 完整烧写 `build_cmake/music-box-avr32.hex`：61196 + 38136 字节，pymcuprog 自校验 OK
- `atprogram verify` 独立校验全部段 OK
- `reset` OK
- user page：完整写入/读回/擦除；部分写入（`-o 16`）与覆盖重写；恢复为全 `FF`
- 硬件 PC 断点：`xTaskIncrementTick`（当前构建 `0x800080F4`）命中，`DS=0x01000124`，`BP[0]=1`
- 数据断点（地址）：`xTickCount`（当前构建 `0x000038EC`）写命中，`DS=0x01004024`，`BP[6]=1`
- 数据断点（地址+值）：以 `xTickCount` 下一拍的值设置 BWD，命中 `BP[6]=1`
- 单步、寄存器读写（r0 写/恢复）、系统寄存器读写（RAR_DBG/SR）
- 二进制 flash 页写入/校验（`-m flash -o 0x7FE00 -f pattern512.bin`）
- `read -m all -f` 生成两个段：flash `0x80000000-0x80080000`、user page `0x80800000-0x80800200`
- `erase_section` 逐页擦除，读回全 `FF`
- Monitor Mode（`DC.MM=1`，`DS=0x04000000`）跨会话恢复成功
- Fuse：GPF31 编程（1→0）、擦除（0→1）、erase-all 后全 `FF`
- 错误路径：`erase -m flash`、超长 user page 写入、越界读均返回退出码 1 和明确错误信息
- 自动化审计：**24/24 通过**（重复 halt/run、PC/数据断点、单步、寄存器、user page、flash 重写、段擦除、Monitor Mode 恢复、fuse 读）
- GDB server（Atmel `avr32-gdb` 6.7.1，Windows）：`target remote`、`info registers`、`x`、`break/continue`、`stepi`、`watch`、`set {int}`（RAM）、`set $r0`、`set $pc`、`detach`、Ctrl-C 全部通过
- EDBG 协议核对：`docs/edbg.pdf` 的 Housekeeping、CMSIS-DAP 分片、AVR32GENERIC 命令/响应、memtype 表逐项对照；单元测试覆盖 `AVR32_USB_MAX_READ/WRITE` 分块和 1..15 分片边界
- 工具报告 `AVR32_USB_MAX_READ/WRITE = 1024`；4 KiB BLOCK 读/写按 4 次 1 KiB 分块，provider 约 58/56 ms，GDB server 4 KiB 读/写约 80/58 ms，校验通过
- `AVR32_QUERY_COMMAND_VERSIONS` 实测 `15:01`（READ v1，其余 v0）；`QUERY_WRITE_METYPES` 包含 `0x94`
- `tools/jtagice3_reset.py` 实测：`END_SESSION(Reset=1)` 后 JTAGICE3 自动重新枚举，product string 恢复，无需插拔

## 8. 限制与注意事项

- **aWire 未实现**（按需求暂缓）。
- **Fuse 写入**：`WGPB/EGPB/PGPFB/EAGPF` 已实现；GPF31 的写/擦已实机验证。**BOOTPROT/EPFL/LOCK/security 等特殊 fuse 未测试**，修改它们可能导致设备无法启动；CLI 要求显式 `yes`。读取 fuse 是安全的。
- `AVR32_CMD_ERASE_SECTION` 在本板固件上不可用；`erase_section` 使用逐页 `EP`。
- `mem write` 是 BLOCK 内存写（RAM/SRAM），**不是** flash 编程；烧写 flash 请使用 `pymcuprog write -f *.hex`。
- `mem read`/`mem write` 的字节是**目标内存顺序**（AVR32 大端）；把 4 字节解释成整数请用 big-endian。
- `mem write` 的字节值默认按**十六进制**解析（与 `mem read` 的 hexdump 一致）；
  需要十进制时写 `0d11`。例如 `mem write 0x31c0 11 22 33 44` 写入
  `11 22 33 44`，而不是 `0B 16 21 2C`。
- BLOCK 单次请求按工具报告的 `2^AVR32_USB_MAX_READ/WRITE` 分块（上限 1 KiB）；不要绕过 provider 直接发 4 KiB READ，否则可能卡死 HID endpoint。
- HID endpoint 被卡住后，`hid.write` 会失败，HID 命令（包括 housekeeping 复位）发不进去；此时只能做 USB 级别的重新枚举。见 5.5。
- Software breakpoint / instruction replacement 未实现；CLI 使用硬件断点。
- CLI 不加载 ELF 符号；GDB server 由 GDB 自己加载 ELF。CLI 的断点/地址需手动输入（可用 `avr32-nm` 查符号）。
- 已提供实验性 GDB server（见 4.5）；trace/Nexus/AUX、RTOS/线程感知未实现。
- 调试建议 1 MHz JTAG。若进入调试失败且 `DS=0x04000000`（DBA=1、DBS=0），通常是 `DC.MM=1`；`halt` 会自动走复位 + `DC=0x3000` 恢复。若仍失败，执行一次 `atprogram ... reset` 或重新上电。
- `atprogram` 与 pymcuprog 不要同时占用 JTAGICE3。

## 9. 参考资料

- `docs/AT32UC3B.pdf`：AT32UC3B 数据手册（内存映射、FLASHC 14.8、OCD 27.3）
- `docs/AVR32UC_TRM_32002F.pdf`：AVR32UC Technical Reference Manual（OCD 寄存器、断点、DINST/DPC）
- `docs/edbg.pdf`：EDBG-based Tools Protocols（AVR32 Generic Protocol 第 6 章）
- Atmel Studio DFP：`D:\Atmel\Studio\7.0\packs\atmel\UC3B_DFP\1.0.29`；
  构建所需头文件已裁剪并内置到 `music-box-avr32/src/DFP/AT32UC3B0512/`
