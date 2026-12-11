# AVR32 音乐盒固件调试复盘（2026-12-10）

> 目标平台：AT32UC3B0512（AVR32B，8 MHz 晶振 → PLL 48 MHz），FreeRTOS + 波表合成 + USB Audio/MIDI/CDC。
> 这一天的核心结论：**三个真实根因**（启动对齐、手写汇编 ABI、FreeRTOS tick 调度），以及**大量因观测方法不可靠造成的误诊**。本文记录根因、误诊、可复用的方法，以及本次对 ASF 的改动审查。

---

## 1. 背景：为什么没有“顺手”的调试器

- AVR32 没有可用的 CLI GDB。Atmel 的 `avr32-gdbserver` 是 `com_atmel_debugger_core.dll` 里的**进程内 TCF 代理**，不是可执行文件、也不监听 TCP；`atbackend` 只暴露 `avr8-gdb-ports` / `armM/A-gdb-ports`。
- 可用的观测手段只有两条：
  1. **`atprogram`**（JTAGICE3）：烧写、`read` 内存、`program`/`reset`（`-xr` 为全局选项）；
  2. **串口**：USART1（PA23/PA24，57600 8N1，CH340→COM20）+ USB CDC（COM18）。
- 经验：**`atprogram read` 会 halt CPU**；两次连续快照“看起来一样”是正常的，不是死机。
- 官方用法是 `atprogram [options] <command> ...`：**`-xr/--external reset` 是全局选项**（“Apply external reset when starting a session”），必须写在**命令之前**；`reset` 才是命令（“Reset all domains and jump to the reset vector”）。每次 `atprogram` 调用（`program` 擦写、`reset`、会话开始的 `-xr`）都会复位 MCU。

---

## 2. 三个真实根因

### 2.1 `.data` 未 8 字节对齐，而 ASF 启动用 `ld.d/st.d`

- **现象**：程序在 `main` 之前就死，串口无输出。
- **根因**：默认链接脚本把 `.data` 的 VMA 放在**非 8 字节对齐**地址；ASF 的 `startup_uc3.S` 用 `ld.d/st.d`（双字）拷贝 `.data`，触发**非对齐访问异常**。
- **修复**（已做）：`startup_uc3.S` 的 `.data` 拷贝和 `.bss` 清零改为 `ld.w/st.w`。
- **更“正统”的替代**：在链接脚本把 `.data` 段 `ALIGN(8)`，保留 `ld.d/st.d`。当前工程用的是 `-mpart=uc3b0512` 的**工具链默认链接脚本**（无 `-T`），所以改启动代码更省事。**两者选一即可，不要都不做。**

### 2.2 手写汇编违反 AVR32 GCC ABI

- **现象**：随机 `W`/`B` 数据总线异常；`SynthStep` 里的 `synth` 指针（编译器放在 r7）变成垃圾。
- **实测 ABI（不要凭记忆）**：
  - 参数：`r12, r11, r10, r9, r8, r7, r6, r5 …`
  - **caller-saved：r0, r8–r12**
  - **callee-saved：r1–r7**
  - 证据：`f()` 序言 `pushm r4-r7,lr`，`h()` 序言 `pushm r1-r7,lr`，r8 被直接使用不保存。
- **修复**（已做）：`SynthRender_avr32.S` 序言/尾声保存 **r0–r7 + r8–r11**：

```asm
pushm r8-r11, lr
stm   --sp, r0-r7
...
ldm   sp++, r0-r7
ldm   sp++, r8-r11, pc
```

> `pushm` 不能跨 r7/r8 分组，所以低组用 `stm/ldm`。

### 2.3 FreeRTOS AVR32 port 的 tick 调度是上游 bug

- **现象**：tick 越来越慢，最终**永久停摆**；`vTaskDelay` 永不返回；任务不再调度；看起来像“冻结/紫重启”。
- **手册（AVR32 架构 doc32000）**：`COUNT` 每个 CPU 周期 +1，**在 COMPARE 匹配时清零**；`COMPARE=0` 会禁用比较中断；写 COMPARE 会清除挂起中断。
- **上游代码**：`prvScheduleNextTick()` 用 `COMPARE += period`。COUNT 已经清零，COMPARE 却每次再加一个周期 → 匹配点越走越远，tick 周期线性增大，直到 `COMPARE` 越过 COUNT 后再也不匹配。
- **修复**（已做，实测 **≈1003 Hz**）：

```c
lCount  = Get_system_register( AVR32_COUNT );
lCycles = lCount + ( configCPU_CLOCK_HZ / configTICK_RATE_HZ );
if( 0 == lCycles ) lCycles = 1;
Set_system_register( AVR32_COMPARE, lCycles );
```

- **佐证**：FreeRTOS 论坛有同名帖 “AVR32 UC3 Error in prvScheduleNextTick”，上游 `port.c` 至今仍是旧写法。**遇到“RTOS 时间不对”，先查上游移植，不要先怀疑应用。**

---

## 3. 误诊与教训（比根因更重要）

| 误判 | 真相 | 教训 |
|---|---|---|
| 崩在 `audio_stats_take`，怪 `divu` 破坏 r12 | 故障快照是**陈旧的**；`divu` 只有 `Rd/Rd+1`（商/余数），编译器完全建模 | **先确认观测数据新鲜、可信，再下结论** |
| 用 `sp[0..2]` 猜异常帧 | 异常 PC 的权威来源是 **`RAR_EX`（SYSREG 72）**，SR 是 `RSR_EX`（40） | **读架构手册，用体系结构寄存器，不要猜栈布局** |
| `-O0 稳定 / -O1 崩溃` | 一次是**拔了 JTAG**跑的，一次是**连着 JTAG**跑的 | **A/B 必须只改一个变量** |
| 崩溃 = 芯片复位 | `RCAUSE=0x200`(JTAGHARD) 是**粘滞**的；跳转到 0 不会更新它 | **区分“真复位”和“跳回启动”** |
| 把 `RC=200` 的重复出现当成 JTAG/OCD 周期性复位 | 实际都是自己连续执行的 `atprogram program`/`-xr reset`；**JTAGICE3 不会自发复位** | **先核对自己下了哪些命令，不要臆造“硬件周期性复位”** |
| CDC 命令触发崩溃 | 禁用 `console_service` 后仍崩 | **用二分排除，不要凭路径直觉** |
| 调试写放在热循环 `g_dbg[25]=b` | 编译器正好用 r9 存 `half` 指针，被调试代码踩掉 | **调试代码也不能踩活寄存器；`g_dbg` 放专用 `.bss`，不放堆/热路径** |
| 把 `g_dbg` 放 0x6550 等地址 | 落在 Newlib 堆/系统栈范围 | **调试区必须用 `nm` 确认不与堆/栈重叠** |

**一条总原则：观测手段本身会改变系统（`atprogram` 的擦写/复位、halt、调试写、栈/堆布局）。任何“崩溃”结论，先问：这是固件行为，还是我自己的调试命令/工具造成的？**

---

## 4. 可复用的调试方法

1. **测量，不猜**
   - ABI：反汇编函数序言/尾声，列出 callee-saved；不要凭“应该是”。
   - 符号：`avr32-nm -n` + 地址映射到函数+偏移。
   - 除法/指令语义：查 CPU 手册（`DIVU` 的 `Rd` 必须偶数、写 `Rd+1`）。
2. **权威寄存器**
   - 异常 PC：`mfsr rX, 72`（`SYSREG_RAR_EX`）；状态：`mfsr rX, 40`（`SYSREG_RSR_EX`）。
   - 快照加 **magic + boot 计数**，避免读到上一次的残留。
3. **控制变量二分**
   - 依次禁用 player / USB(`udc`) / console+MIDI / PDCA(`audio_start`) / audio task / control，直到最小复现。
   - 本例最终把范围缩到“只有 control+idle+tick”，直接指向 tick。
4. **不扰动观测**
   - 栈：`uxTaskGetStackHighWaterMark`（单位是**字**，0 = 溢出）；编译期 `-fstack-usage`。
   - 计时：`configTICK_USE_TC=1` 的硬件 TC 比 COUNT/COMPARE 更稳。
   - 日志：**pyserial 后台 server** 常驻写 `tools/serial.log`；不要弹独立的 pwsh 窗口。
5. **对照上游/论坛/手册**
   - 同一份 `port.c` 在 FreeRTOS 官方/ASF/论坛里往往已有 known issue。
   - 本次 tick 问题就是“上游 bug + 手册语义”两者对上才定死的。

---

## 5. 工具链与环境坑

- **PowerShell**
  - `0x8000xxxx` 会被当 **有符号 Int32**，范围判断要用 `[uint32]`/hex 字符串；
  - `$n:` 会被解析成作用域；`rd` 是 `Remove-Item` 别名；
  - `atprogram` 的 `-v` 位置放错会导致**固件根本没烧**；
  - `&&/||/三元` 在 5.1 不可用；多行原生参数用 here-string。
- **atprogram**（`atprogram [options] <command> ...`）
  - `-xr/--external reset` 是**全局选项**，写在**命令之前**；`reset` 是命令（复位所有域并跳到复位向量）。`... reset -xr` 这种把选项放在命令后的写法不规范。
  - `read` 会 halt；大块/分块读不可靠，**小块读**。
  - **JTAGICE3 不会自发复位 MCU**；所有复位都来自 `atprogram program`（擦写）或 `reset`/`-xr`。连续两条 `atprogram` 命令之间固件会先运行几秒，日志里看似“3 s 后重跑”，其实是第二条命令——先核对自己下了哪些命令。
- **链接/编译**
  - `--direct-data`、`-mrelax` 曾参与误导；`-O0` 逐文件覆盖只是诊断，不是最终状态。
  - `-mpart=uc3b0512` 默认链接脚本无 `-T`，`.data` 对齐问题由此而来。
- **串口**
  - 调试 USART：PA23(TXD)/PA24(RXD)，57600；USB CDC 枚举为 COM18，CH340 为 COM20。
  - 不要用 `pythonw` 起后台进程（会继承控制台句柄、卡住工具输出），用受管后台任务。

---

## 6. 本次对 ASF 的改动审查

`git diff` 显示 ASF 只动了两个文件：

| 文件 | 改动 | 结论 |
|---|---|---|
| `ASF/avr32/utils/startup/startup_uc3.S` | `.data` 拷贝 / `.bss` 清零：`ld.d/st.d` → `ld.w/st.w` | **必要，保留**（根因 2.1）；或改链接脚本 `.data ALIGN(8)` 后回退 |
| `ASF/avr32/drivers/intc/intc.c` | `_get_interrupt_handler()` 里加 `BOOT_BUMP(0x18)` | **纯调试残留，应回退** |

**其余 ASF 不需要改。** 时钟（`user_board.h` 已是 `BOARD_OSC0_HZ 8000000`、`PLL0_MUL=6`）、INTC、PDCA、USB、SSC 的配置与手册一致。

### 非 ASF 的调试残留（提交前清理）

- `FreeRTOS/tasks.c`：两处 `BOOT_BUMP` → 删。
- `FreeRTOS/compat/compat.c`：`vApplicationIdleHook` 里的 `BOOT_BUMP/BOOT_SR` → 删；**栈溢出/malloc 钩子保留**（有用）。
- `Config/FreeRTOSConfig.h`：
  - `configUSE_PREEMPTION` **已改回 `1`**（抢占可用）。注意 `configCHECK_FOR_STACK_OVERFLOW=2` 在该端口/版本上会误报 `STACK OVERFLOW: IDLE`（填充字节校验不可靠），改用 `1`（只比较栈指针）后正常，已验证连续 140 s、tick≈1001 Hz 无复位；
  - `configASSERT` 写 `0x1707C` 的魔数 → 已改回简单死循环；
  - `configUSE_IDLE_HOOK` 随 idle 钩子一起删除，置 `0`；
  - `configTOTAL_HEAP_SIZE` 由 12 KB 提到 24 KB（audio/player/control 三个任务栈约 16 KB，必须）。
- `FreeRTOS/portable/GCC_AVR32_UC3/exception.S`：故障注入（USART 字符 + RAR 快照 + 固定地址写）→ **已整体回退为 `rjmp $`**。
- `main.c`：`S1..S13` 的 `mark()`、`report()`、`g_dbg` 清零点 → **已删除**。
- `SynthConfig.h`：`SYNTH_FILTER_ORDER 1 → 0` 是**真实的调参**（多声部），确认意图后保留。

---

## 7. 当前状态与收尾清单

**已验证**
- tick 实测 **1003 Hz**（`t` 每 5 s +5017）；
- `act=16`（16 声部），`aud/wake` 每秒 +1000；
- 栈高水位健康（audio/player/control 分别约 1460/455/1986 字空闲）；
- `-O1`、**抢占开启**，连续 140 s 心跳 `t` 单调增长（≈1001 Hz），无复位。

**收尾**
1. ~~回退调试残留~~ —— 已完成：`bootmark.h` 删除，`intc.c`/`tasks.c`/`compat.c`/`main.c`/`app_audio.c`/`PlayerRt.c`/`SynthCore.c` 的 `BOOT_*`/`g_dbg`/调试打印全部清除，`exception.S` 的故障注入恢复为 `rjmp $`。
2. `startup_uc3.S` 的 `ld.w/st.w` 保留（或改用链接脚本对齐）。
3. `configUSE_PREEMPTION=1` 已开启；`configCHECK_FOR_STACK_OVERFLOW` 用 `1`（`2` 在该端口会误报 IDLE）。
4. 重新跑一次长稳（>10 min），确认无 tick 停摆、无总线异常。
5. 提交时只带真实修复（启动对齐、ABI、tick），不带调试脚手架。

---

## 附：关键地址/命令速查

| 项 | 值 |
|---|---|
| 调试 USART | `0xFFFF1800`，PA23/PA24，57600 8N1 |
| USB CDC / CH340 | COM18 / COM20 |
| `RAR_EX` / `RSR_EX` | SYSREG 72 / 40 |
| Flash 起始 / app | `0x80000000` / `0x80010000` |
| 构建 | `tools/build_rtos.ps1`（`-O1`，`-mpart=uc3b0512`） |
| 烧写/复位 | `atprogram -t jtagice3 -i JTAG -d at32uc3b0512 program -f …`，`… reset -xr` |
| 串口日志 | pyserial 后台 server → `tools/serial.log` |
