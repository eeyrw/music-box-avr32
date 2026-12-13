# Flash layout — recorded, deliberately unchanged

Status: **记录一笔，暂不改**（用户另一个任务在研究烧写，先不动构建/链接布局）。

## 现状（来自 `build_cmake/music-box-avr32.map` 与 `docs/AT32UC3B.pdf`）

- 镜像链接在 **0x80000000**，入口 `_trampoline`；`trampoline_uc3.S` 的 `.org 0x2000` 把
  **0x80000008–0x80001FFF（8 KB）填成 0x00**。
- AT32UC3B 的 `BOOTPROT` 出厂值 `011b`：pages 0–15（**0x80000000–0x80001FFF，8 KB**）
  **只能被 JTAG chip erase 擦除/编程**；普通 `atprogram program` 会以 `LOCKE` 失败。
- 应用真实占用：`.text` 0x80002008、`.rodata` 0x8000F200–0x80017DC8、`.data` LMA
  0x80017DC8、`.bss` 0x738+；hex 跨度约 **0x80000000–0x800184F7**。
- `g_waveTableBank` @0x8000F790（30 676 B）、`g_sspl_data` @0x80016F64（2 229 B），
  均在 `.rodata`，VMA=LMA，原地读取（不进 RAM）。
- `.data` VMA = 0x4（4 mod 8）——8 字节对齐对象放进去会踩 `ld.d/st.d` 的未对齐陷阱（目前无）。

## 两个可选方向（未执行）

**A. 保持 0x80000000（当前构建）**
- 必须先 **JTAG chip erase**（清除 BOOTPROT/安全位），再 program 整个 hex；
- **代价**：出厂 USB ISP bootloader（pages 0–15）被永久销毁，以后只能 JTAG 更新。

**B. 保留 bootloader（推荐给烧写实验）**
- 去掉 `trampoline_uc3.S` 的 `.org 0x2000` 填充，改链接到 **0x80002000**（`-Wl,-Ttext=0x80002000 -Wl,-e,_start`），
  **绝不写 0x80002000 以下**；无需 chip erase，pages 0–15 保持受保护且完好。
- 应用落到 0x80002000–0x8001A4F7 左右；bank/SSPL 随之平移。

## 其他已确认（不改）

- FWS=1 @51.2 MHz 正确（`flashc_set_bus_freq(sysclk_get_cpu_hz())` 先于切换 PLL0 源）。
- `--gc-sections` 丢弃了 `flashc` 的写/擦路径（当前无 flash 任务）；新增烧写代码时需调用
  `flashc_clear_page_buffer`→32-bit 写入→`flashc_write_page`/`flashc_memset64`，
  目标 ≥ 0x800184F8（或方向 B 下 ≥ 0x8001A4F8），并按页（512 B）对齐。
- `-R .eeprom/.fuse/.lock/.signature` 对 AVR32 ELF 是空操作；`--rodata-writable` 仅清段标志，
  不产生 RAM 副本。
