# FreeRTOS AVR32（AT32UC3B0512）移植笔记

> 平台：AT32UC3B0512（AVR32A 微架构，Big-Endian，19.2 MHz 晶振）
> 时钟：PLL0 = 19.2 × 8 / 3 = **51.2 MHz**（CPU/PBA），PLL1 = 19.2 × 5 / 2 = **48 MHz**（USB）
> 内核：FreeRTOS（GCC_AVR32_UC3 port），tick = COUNT/COMPARE，1 kHz
> 调试：JTAGICE3 + `pymcuprog`/`pyedbglib` fork + `avr32-gdb`

本文记录这次移植中真正踩过的坑、AVR32 与 ARM/Cortex-M 不同的地方，以及用
JTAG/GDB 验证移植层的方法。参考手册：`docs/AVR32UC_TRM_32002F.pdf`、
`docs/AT32UC3B.pdf`、`docs/avr32_arch.pdf`。

---

## 1. 先记住 AVR32A 的异常模型

UC3B 是 **AVR32A** 微架构，不是 AVR32B：

- **中断/异常现场由硬件自动压栈**，没有 Cortex-M 那样的影子寄存器组。
- INT0..INT3 进入时，硬件把 **R8–R12、LR、PC、SR** 压到系统栈。
- 普通异常（非 INT）只压 **PC、SR**。
- `scall` 在 supervisor/user 模式下压 **PC、SR**；在其他模式（中断里）不压栈，
  只把返回地址放 LR。因此 **`taskYIELD()`/`scall` 不能在 ISR 里调用**。
- 返回：
  - `rete`：从 INT/普通异常返回，INT 还会弹回 R8–R12、LR。
  - `rets`：从 `scall` 返回，弹回 SR/PC。

### 1.1 INT 的硬件栈帧（低地址 → 高地址）

```text
R8, R9, R10, R11, R12, LR, PC, SR
```

FreeRTOS 的 `portSAVE_CONTEXT_OS_INT` 在它下面再压 R0–R7 和
`ulCriticalNesting`，所以完整布局是：

```text
低地址
  ulCriticalNesting
  R7
  R6
  R5
  R4
  R3
  R2
  R1
  R0
  R8          <-- 硬件帧从这里开始
  R9
  R10
  R11
  R12
  LR
  PC
  SR
高地址
```

`rete` 正好按这个硬件帧弹栈，所以 `portRESTORE_CONTEXT_OS_INT` 在恢复完
R0–R7 后必须让 SP 恰好指向 R8。

### 1.2 `stm --sp` / `ldm sp++` 的方向很容易搞错

AVR32 的 `stm --sp, r0-r7` 是按寄存器号 **从 0 到 7** 依次预减存储：

```text
R0 存在最高地址，R7 存在最低地址
```

`ldm sp++, r0-r7` 则相反：从最低地址先装 R7，最后装 R0。所以
`pxPortInitialiseStack()` 里先写 R8…R7、最后写 `ulCriticalNesting` 的
顺序，和 `portRESTORE_CONTEXT()` 的 `ldm` 顺序是配套的。**不要按源码里
注释的“R0..R7”直觉去改**，改之前先对照手册的 STM/LDM Operation 伪代码。

### 1.3 `scall` 的栈帧顺序

`scall` 在 supervisor/user 模式下执行：

```text
*(--SPSYS) = PC + 2;   // PC 在较高地址
*(--SPSYS) = SR;       // SR 在较低地址
```

所以 `portSAVE_CONTEXT_SCALL()` 里 `r7[-2*4] = SR`、`r7[-1*4] = PC`
是对的。它把 SCALL 的 SR/PC 重新排成和普通任务上下文相同的布局，最后用
`rets` 返回。

### 1.4 SR 模式位

SR[24:22] = M2:M0：

| 值 | 模式 |
|---:|---|
| 000 | Non-maskable |
| 001 | Supervisor |
| 010 | INT0 |
| 011 | INT1 |
| 100 | INT2 |
| 101 | INT3 |
| 110 | User |

`portINITIAL_SR = 0x00400000` 就是设成 supervisor（M=001）。
移植层用 `bfextu r0, r0, 22, 3` 判断“tick 是否打断了更高优先级 ISR”：

```text
mode > 1  ->  不保存/不恢复任务 SP，直接回到被打断的 ISR
```

这条逻辑在 INT0 tick 打断 INT1/INT2/INT3 时是必须的。

---

## 2. 任务上下文布局

`pxPortInitialiseStack()` 生成的栈（低 → 高）：

```text
ulCriticalNesting
R7
R6
R5
R4
R3
R2
R1
R0
SR
PC
LR
R12
R11
R10
R9
R8
```

- 第一个参数放 **R12**（AVR32 ABI）。
- 初始 LR 是 `0xDEADBEEF`，任务函数不应该返回。
- 初始 SR = supervisor + 允许中断。
- `portRESTORE_CONTEXT()` 先读 `ulCriticalNesting`，再 `ldm r0-r7`，
  跳过 SR/PC，`ldm r8-r12, lr`，最后用 `ld.w pc` 跳到任务入口。

`portRESTORE_CONTEXT_OS_INT()` 和 `portRESTORE_CONTEXT_SCALL()` 最终都会
把栈整理成同一布局，所以任务第一次启动、tick 抢占、`taskYIELD()` 三条路径
可以共用同一套上下文格式。

---

### 2.1 GCC AVR32 ABI（来自 `/home/yuan/avr32_gcc_install/src/gcc`）

`gcc/config/avr32/avr32.h` 里可以直接查到：

- `FIXED_REGISTERS`/`CALL_USED_REGISTERS`：
  - **R0–R7：callee-saved**（被调用函数必须保存）
  - **R8–R12：caller-saved**（调用者负责保存）
  - R13=SP、R14=LR、R15=PC
- 第一个参数在 **R12**，返回值也在 R12。
- `STACK_BOUNDARY = 32`、`PREFERRED_STACK_BOUNDARY = 32`（默认），
  只有加 `-mforce-double-align` 才变成 64。
- 这也解释了 port 的分工：中断入口硬件保存 caller-saved 的 R8–R12，
  `portSAVE_CONTEXT_*` 再保存 callee-saved 的 R0–R7；SCALL 入口硬件
  不保存 R8–R12，所以 SCALL 版本必须自己保存 R8–R12/LR。

---

## 3. Tick：COUNT/COMPARE，51.2 MHz 下 1 kHz 是精确的

`configTICK_USE_TC == 0`，tick 用 CPU 的 COUNT/COMPARE：

```c
period = configCPU_CLOCK_HZ / configTICK_RATE_HZ;
Set_system_register(AVR32_COMPARE, period);
```

- COUNT 在 `COUNT == COMPARE` 时由硬件清零，并产生 compare 中断。
- 因此下一次中断只需写 `COMPARE = period`，**不要写 `COUNT + period`**：
  后者会把每次中断入口延迟累加进去，tick 会越来越慢。
- 51.2 MHz / 1000 Hz = **51200**，整数，所以 **1 kHz 是精确的**，不需要
  改成近似 tick。实测 `COMPARE`（sysreg 0x10C）= `0xC800` = 51200。

### 3.1 这次真正抓到的 bug：48 MHz 宏没跟着 19.2 MHz 改

Rev2 换 19.2 MHz 晶振后，`FreeRTOSConfig.h` 里仍然是：

```c
#define configCPU_CLOCK_HZ (48000000UL)
```

于是 tick 周期 = 48000 cycles，而 CPU 实际 51.2 MHz：

```text
tick = 51.2e6 / 48000 = 1066.7 Hz
```

所有 `vTaskDelay()`、`pdMS_TO_TICKS()`、队列超时、时间片都短了 **6.25%**。
用 JTAG 实测（halt → 读 `xTickCount` → resume → sleep 5 s → halt）：

```text
修复前：5.015 s 内 5339 ticks ≈ 1064.6 Hz
修复后：5.015 s 内 5005 ticks ≈ 998.0 Hz（剩余误差是 halt/resume 开销）
```

修复：

```c
#define configCPU_CLOCK_HZ (51200000UL)
#define configPBA_CLOCK_HZ (51200000UL)
```

并在 `main.c` 加了编译期保护：

```c
#if (configCPU_CLOCK_HZ != (BOARD_OSC0_HZ * CONFIG_PLL0_MUL / CONFIG_PLL0_DIV))
#error "configCPU_CLOCK_HZ does not match PLL0 output"
#endif
```

以后换晶振/PLL，编译就会直接报错，不会悄悄改掉整个系统时间基准。

> 如果将来 CPU 频率不能被 tick 频率整除，**不要硬撑 1 kHz**：
> 选最接近的整数 `COMPARE`，并在文档/宏里明确写实际 tick（例如
> `configTICK_RATE_HZ` 用近似值），否则所有延时都会系统性偏移。

---

## 4. 中断优先级与嵌套

当前工程：

| 中断 | 级别 |
|---|---|
| FreeRTOS tick（CORE_COMPARE） | INT0 |
| PDCA（I2S 半块） | INT0 |
| USB（USDD） | INT0 |

同级中断不会互相嵌套（硬件自动屏蔽同/低优先级）。tick 打断更高优先级
ISR 的情况由前面说的 mode > 1 分支处理。

注意：

- AVR32 没有独立的“中断栈”，ISR 使用当前任务的栈。因此任务栈必须给
  ISR 留余量（`portSTACK_LIMIT_PADDING 32` 只是检测余量，不提供空间）。
- 所有会调用 FreeRTOS API 的 ISR 必须使用 `portENTER_SWITCHING_ISR()` /
  `portEXIT_SWITCHING_ISR()` 或等价的 save/restore 宏；普通 ISR 不能
  直接 `taskYIELD()`。
- `vTick` 里 `portENTER_CRITICAL()` 会暂时关中断，`portEXIT_CRITICAL()`
  会重新开中断；这是 Atmel 原版 port 的设计，配合 mode 检查使用。

---

## 5. 栈、对齐和内存

- AVR32UC **只要求 word（4 字节）对齐**。`ld.d/st.d` 虽然操作 8 字节，
  但 UC3B 明确支持 **word-aligned** 的 doubleword 访问，硬件会自动拆成
  两次 word 访问（AT32UC3B 手册 §6.3.5 / Table 6-1）；只有非 word 对齐
  才会触发地址异常。8 字节对齐只是性能更好，不是正确性要求。
- GCC 源码也一致：`gcc/config/avr32/avr32.h` 里
  `STACK_BOUNDARY = 32`、`PREFERRED_STACK_BOUNDARY = 32`
  （除非加 `-mforce-double-align`）。所以 FreeRTOS 的
  `portBYTE_ALIGNMENT = 4` 是正确的，不需要强行改成 8。
- 因此 `.data` 的 VMA = 4 mod 8 不会让 `ld.d/st.d` 失效；之前审计里
  “必须 ALIGN(8) 否则 trap”的结论对 UC3B 不成立。仍可做 8 字节对齐
  以提升性能，但不是 bug。
- 实测堆剩余（6 个任务创建后）：`xFreeBytesRemaining ≈ 1200` 字节，
  `xMinimumEverFreeBytesRemaining` 也是 1200。**余量很小**：
  再加大任务栈、加新任务或让 newlib `malloc` 参与，就可能失败。
  当前任务栈总量约 22 KB（audio 6 KB、control 8 KB、player 2 KB、
  button/LED 各 1 KB、idle 4 KB），`configTOTAL_HEAP_SIZE = 24 KB`。
- `configCHECK_FOR_STACK_OVERFLOW = 2` + `portSTACK_LIMIT_PADDING 32`，
  ISR 帧压到任务栈底部之前能被检测到。

---

## 6. AVR32 独有的坑（和 Cortex-M 很不一样）

### 6.1 Big-Endian vs USB PCM Little-Endian

- AVR32 内存/指令是 **big-endian**。
- USB Audio Class 的 PCM 样本在总线上是 **little-endian**。
- 所以 `udi_audio_fill_pkt()` 里必须显式写 `LSB, MSB`，不能直接把
  `int16_t*` 当字节流发出去：

```c
pkt[i * 2 + 0] = (uint8_t)(v);
pkt[i * 2 + 1] = (uint8_t)((uint16_t)v >> 8);
```

- 调试器读内存返回的是**目标顺序（大端）**；读寄存器/系统寄存器则是
  协议里的 little-endian 32 位字。两者不要混。

### 6.2 调试 GDB 的 endianness

`gdbserver.py` 已经处理：

- `g/G` 寄存器按 GDB 期望的大端 hex 输出；
- `m/M/X` 内存按目标字节序原样传输；
- 非对齐写（`set {char}` / `set {short}`）会先读对齐字、改字节、再写回。

实测 `x/4bx`、`set {char}`、`set {short}` 都正确。

### 6.3 EVBA / 异常向量表

- 启动代码 `startup_uc3.S` 会设置 EVBA 到 `_evba`。
- 向量表在 `.exception` 段，`.balign 0x200`；当前表约 0x1A8 字节，
  距离 0x200 只剩很小余量。再加 `_intN` stub 前先看 `avr32-nm`。
- 如果 `_init_startup()` 没有被调用，`set_cpu_hz()`/newlib 的时基不会
  自动设置；本工程 `main()` 自己调 `sysclk_init()` 和
  `init_dbg_rs232_ex()`，所以没出问题，但不要假设 `_init_startup` 跑过。

### 6.4 PLL / Flash wait state

- PLL0 = 19.2 × 8 / 3 = 51.2 MHz，VCO = 153.6 MHz（在 80–240 MHz 内）。
- `sysclk_init()` 在切到 PLL0 之前调用
  `flash_set_bus_freq(sysclk_get_cpu_hz())`，51.2 MHz 需要 FWS=1。
- 不要把 `BOARD_OSC0_HZ`（19.2 MHz）当成 CPU 频率；它是晶振频率。

### 6.5 USBB DPRAM / EPSIZE

- UC3B USBB 的 DPRAM 只有 **960 字节**。
- `wMaxPacketSize=66` 是合法的，但控制器 EPSIZE 只能编码
  8/16/32/64/128/256/512/1023，所以 `udd_format_endpoint_size(66)`
  会向上取到 128；EP6 双 bank 占 256 字节。
- 端点总内存刚好放得下；再加端点/加大包要重新核算 DPRAM。

### 6.6 `AVR32_COUNT` 会在 compare match 清零

这决定了 tick 的写法：写 `COMPARE = period`，不是 `COUNT + period`。
如果误写成累加，tick 会随着中断延迟越来越慢，最后“看起来像死机”。

### 6.7 `scall`/`taskYIELD()` 不能在 ISR 里用

- ISR 里 `scall` 时 SR 模式不是 supervisor/user，硬件不会压 PC/SR 帧，
  只改 LR，FreeRTOS 的 `SCALL` 上下文保存会错位。
- 需要从 ISR 唤醒任务时用 `vTaskNotifyGiveFromISR()` /
  `xQueueSendFromISR()` + `portYIELD_FROM_ISR()` 的正确形式（本 port 的
  `portYIELD()` 是 `scall`，所以不要在 ISR 里直接调用它）。

---

## 7. 用 JTAG/GDB 验证移植层

### 7.1 Linux 虚拟环境

不要用仓库里的 Windows venv。Linux 下新建：

```bash
python3 -m venv .venv-linux
.venv-linux/bin/pip install appdirs pyusb hidapi intelhex pyyaml pyserial
```

运行：

```bash
PYTHONPATH=pyedbglib-fork:pymcuprog-fork \
  .venv-linux/bin/python -m pymcuprog.avr32debug \
  -t jtagice3 -d at32uc3b0512 -c 1M \
  -e "info; halt; regs; status; run"
```

### 7.2 GDB server

```bash
PYTHONPATH=pyedbglib-fork:pymcuprog-fork \
  .venv-linux/bin/python -m pymcuprog.gdbserver \
  -t jtagice3 -d at32uc3b0512 --port 3333 --once -v
```

另开一个终端：

```gdb
file build_linux_cmake/music-box-avr32.elf
set architecture avr32:uc
target remote 127.0.0.1:3333

info registers
p/x g_volume
x/4wx &g_volume
break xTaskIncrementTick
continue
stepi
set $r0 = 0x12345678
p/x $r0
set {int}&s_stats = 0xdeadbeef
x/4bx &s_stats
watch xTickCount
continue
detach
```

本次在 Linux 上实测通过：`info registers`、`p`、`x`、`break`、`stepi`、
`set $rN`、`set {char/short/int}`、`watch`、`Ctrl-C`、`detach`。
`set target-async on` 不被这个 GDB 支持；用 `timeout -s INT` 发 SIGINT
可以触发 server 的 halt（回 `S02`）。

### 7.3 测 tick 频率的脚本思路

不要用 GDB 断点逐 tick 计数（太慢）。直接用 pymcuprog 后端：

```python
avr.halt_cpu()
t1 = time.monotonic(); tick1 = read_u32(0x38c4)   # xTickCount
avr.resume()
time.sleep(5)
avr.halt_cpu()
t2 = time.monotonic(); tick2 = read_u32(0x38c4)
print((tick2 - tick1) / (t2 - t1))
```

本次就是靠它抓到 1064.6 Hz 的 tick。`xTickCount` 地址随构建变化，
用 `avr32-nm -n build_linux_cmake/music-box-avr32.elf | grep xTickCount`
查。

### 7.4 常用符号

```bash
avr32-nm -n build_linux_cmake/music-box-avr32.elf | \
  grep -E ' (xTickCount|pxCurrentTCB|ulCriticalNesting|uxCurrentNumberOfTasks|uxTopReadyPriority|xFreeBytesRemaining)$'
```

当前构建（示例）：

```text
ulCriticalNesting       0x00000230
xTickCount              0x000038c4
pxCurrentTCB            0x00003898
uxCurrentNumberOfTasks  0x000038d0
uxTopReadyPriority      0x000038fc
xFreeBytesRemaining     0x00009908
```

---

## 8. 已修复/已验证清单

| 项 | 结果 |
|---|---|
| AVR32A INT/SCALL 栈帧与 `rete`/`rets` | 对照手册逐项核对，布局一致 |
| 任务初始栈 ↔ `portRESTORE_CONTEXT` | 一致；首个任务能正常启动 |
| tick 1 kHz | `COMPARE=51200`，51.2 MHz 下精确；修复了 48 MHz 宏 |
| 上下文切换 | `pxCurrentTCB` 在 idle/任务间变化；`ulCriticalNesting` 稳定为 0 |
| GDB 寄存器/内存/断点/watch | Linux 实测通过 |
| big-endian 字节/半字/字读写 | 实测正确 |
| UAC1 async 发包 | `p31/p32/p33` 动态分布，`epfail=0` |

## 9. 仍建议关注

- **堆只剩 ~1.2 KB**：`configTOTAL_HEAP_SIZE` 或 control 任务 8 KB 栈
  可以按实际用量再收紧/放宽，建议加 `xPortGetFreeHeapSize()` 到 CDC 诊断。
- **`.data` VMA=4 mod 8**：对 UC3B 不是正确性问题（word-aligned
  `ld.d/st.d` 合法）；如果追求性能，可在链接脚本里 `ALIGN(8)`。
- **EVBA 余量**：向量表接近 0x200，新增中断 stub 前先量。
- **`_init_startup` 未调用**：如果以后依赖 newlib 的 `set_cpu_hz()` 或
  `configHEAP_INIT`，需要显式调用或把相应初始化搬到 `main()`。
- **任务栈总量偏紧**：新增任务/加大栈前先看 `xMinimumEverFreeBytesRemaining`。
