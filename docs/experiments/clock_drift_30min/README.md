# USB Audio 30 分钟时钟漂移实验

> 日期：2026-12-13
> 硬件：AT32UC3B0512 Rev2（19.2 MHz 晶振）
> 固件：Asynchronous UAC1、`tSamFreq=32000`、`wMaxPacketSize=66`
> PC：Linux，USB Full-Speed；实验期间停止 PipeWire/WirePlumber，直接使用 `hw:1,0`

## 1. 目的

观察板子 I2S（标称 32000 Hz）与 PC USB SOF（标称 1 kHz）之间的长期漂移，
统计 Asynchronous packetizer 实际产生了多少次：

- **+1 样本帧**（33 samples = 66 bytes）
- **-1 样本帧**（31 samples = 62 bytes）
- 正常 32 samples = 64 bytes

并确认环形缓冲水位是否长期稳定、是否出现 `drop/under/epfail`。

## 2. 方法

脚本：`tools/audio_diag/clock_drift.py`
分析：`tools/audio_diag/clock_drift_analyze.py`

1. 停止 PipeWire/WirePlumber，`arecord -D hw:1,0 -f S16_LE -r 32000 -c 1 -t raw`
   持续录音到 `/dev/null`，保持 alt 1 不关闭。
2. 通过 CDC `/dev/ttyACM1` 每 30 秒发 `C`，读取：
   `UAC drop under pkt epfail lvl en p31 p32 p33`。
3. 在流仍打开时读取最终计数，然后才关闭 `arecord`，避免 alt 重开导致计数器清零。
4. 如果中途 `en` 变化或 `pkt` 回退，判定为流重开并中止。
5. 前 10 分钟视为 PI/水位稳定期；长期漂移用最后 20 分钟线性拟合。

本目录保存本次实验的原始数据和报告：

```text
docs/experiments/clock_drift_30min/
├─ README.md                       # 本报告
├─ clock_drift_30min.csv           # 每 30 秒的 pkt/p31/p32/p33/lvl/... 原始记录
├─ clock_drift_30min_summary.txt   # 脚本自动生成的 30 分钟汇总
└─ run.log                         # 实验运行日志（每 30 秒一行）
```

可复用脚本仍在：

- `tools/audio_diag/clock_drift.py`
- `tools/audio_diag/clock_drift_analyze.py`

## 3. 结果

### 3.1 30 分钟总量

| 项目 | 数值 |
|---|---:|
| 测量时长 | 1800.43 s |
| USB 帧 / 包数 `pkt` | 1,800,132 |
| 32 样本帧 `p32` | 1,689,946 |
| +1 样本帧 `p33` | **64,422** |
| -1 样本帧 `p31` | **45,764** |
| 净多/少样本 `p33 - p31` | **+18,658** |
| 总样本数 | 57,622,882 |
| 平均每帧样本 | **32.010365** |
| 相对 32 样本/帧的漂移 | **+323.9 ppm** |
| `drop / under / epfail` | **0 / 0 / 0** |
| 环形水位范围 | 970–1211（最终 1113） |

### 3.2 最后 20 分钟线性拟合（去掉启动瞬态）

| 项目 | 数值 |
|---|---:|
| `p33 - p31` 斜率 | **+10.3162 样本/s** |
| 折合 | **+37,138 样本/小时** |
| 帧率 | 999.84245 帧/s |
| 每帧净多样本 | +0.0103178 |
| 平均每帧样本 | **32.010318** |
| 漂移 | **+322.4 ppm** |
| 环形水位斜率 | **-0.026 /s**（基本不漂） |

### 3.3 +1 / -1 事件频率

按 30 分钟总量折算：

| 事件 | 每分钟 | 每小时 |
|---|---:|---:|
| +1（33 样本） | ≈ 2,147 | ≈ 128,813 |
| -1（31 样本） | ≈ 1,525 | ≈ 91,506 |
| 净 +1（漂移） | ≈ 622 | ≈ 37,307 |

> 注意：`p31`/`p33` 的绝对数量包含 PI 控制器围绕环形水位的“抖动”；
> **净差值 `p33 - p31` 才是时钟漂移**。本例中 30 分钟净多 18,658 个样本，
> 正好对应 +322 ppm 的长期速率差。

## 4. 时钟分解

PC 侧同时记录了 `pkt / time.monotonic()`：

```text
host SOF（相对 PC monotonic） = 999.84245 Hz   ≈ -158 ppm
```

结合 packetizer 的 `32.010318 samples/frame`：

```text
板子 I2S（相对 PC monotonic） ≈ 32005.28 Hz   ≈ +165 ppm
板子 I2S（相对 host SOF）     ≈ 32010.32 Hz   ≈ +322 ppm
```

也就是说：

- PC 的 USB SOF 相对 PC monotonic 慢了约 **158 ppm**；
- 板子 I2S 相对 PC monotonic 快了约 **165 ppm**；
- 两者叠加，USB Audio 侧看到约 **+322 ppm** 的漂移。

> `time.monotonic()` 不是绝对时间基准，PC 的 USB 控制器也可能使用独立时钟/
> 扩频时钟，因此不能唯一分离“板子晶振误差”和“PC 时钟误差”。
> **直接可测、对 USB Audio 有意义的量是板子 I2S 相对 host SOF 的 +322 ppm。**

## 5. 结论

1. 30 分钟内 Asynchronous packetizer 共发出 **64,422 次 +1 样本帧**和
   **45,764 次 -1 样本帧**，净多 **18,658 个样本**。
2. 长期漂移约 **+322 ppm**，折合约 **+37,300 样本/小时**。
3. 环形水位长期稳定（最后 20 分钟斜率约 -0.026 样本/s），没有持续增长/排空。
4. `drop=0 under=0 epfail=0`，说明预提交 + 31/32/33 动态包长在 30 分钟尺度上
   工作正常，没有因为时钟漂移产生欠载或丢包。
5. 该漂移量约为 100 ppm 的 3.2 倍；如果以后要减小它，需要：
   - 用更高精度的 19.2 MHz 晶振/负载电容校准；
   - 或改用能精确锁定 USB SOF 的 synchronous/feedback 方案（成本/复杂度更高）。

## 6. 复现

```bash
# 先停止 PipeWire/WirePlumber，释放 hw:1,0
systemctl --user stop wireplumber pipewire.socket pipewire-pulse.socket pipewire

.venv-linux/bin/python tools/audio_diag/clock_drift.py \
    --seconds 1800 --interval 30 \
    --out tools/audio_diag/out/clock_drift_30min.csv

.venv-linux/bin/python tools/audio_diag/clock_drift_analyze.py \
    tools/audio_diag/out/clock_drift_30min.csv --skip-seconds 600

# 实验结束后恢复
systemctl --user start pipewire.socket pipewire-pulse.socket pipewire wireplumber
```
