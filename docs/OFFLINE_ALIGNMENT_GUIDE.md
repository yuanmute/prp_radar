# 雷达-相机离线时间配准操作指南

本指南对应项目当前不具备实体雷达和摄像头的阶段。所有命令都可以在
`<项目根目录>` 中直接运行，不会访问硬件，只需要 Python 3.10 及以上的标准库。

## 1. 当前代码解决什么问题

`simulate_session.py` 生成一套结构完整的模拟采集会话，其中包含：

- 相机帧及纳秒时间戳；
- 雷达测量周期及纳秒时间戳；
- 每个雷达周期内的目标；
- 相机时钟与雷达时钟之间的锚点；
- 已知的时钟偏移、漂移和随机丢帧。

`time_alignment.py` 读取上述会话，将雷达时钟换算到相机时钟，然后为每个
相机帧寻找最近的雷达周期。它还会统计匹配率、平均时间差、95% 分位时间差，
并生成可供后续训练程序读取的雷达-图像配对表。

## 2. 第一次运行

在 PowerShell 中进入项目：

```powershell
cd <项目根目录>
```

生成 10 秒模拟数据：

```powershell
python scripts/alignment/simulate_session.py --output data/sessions/simulated_demo
```

执行时间配准：

```powershell
python scripts/alignment/time_alignment.py --session data/sessions/simulated_demo
```

运行自动化测试：

```powershell
python -B -m unittest discover -s tests -v
```

会话目录不完整或清单格式不符时，`time_alignment.py` 会打印一行以 `[错误]` 开头的说明并以非零状态退出。

## 3. 输出文件怎么看

配准结果位于：

```text
data/sessions/simulated_demo/derived/time_alignment/
├── matches.csv
├── aligned_targets.csv
└── alignment_report.json
```

- `matches.csv`：每个相机帧对应的最近雷达周期、时间差和匹配状态。
- `aligned_targets.csv`：把已匹配雷达周期中的目标展开到相机帧，可作为后续数据集转换输入。
- `alignment_report.json`：匹配率、平均误差、P95 误差、最大误差和时钟模型。

`matches.csv` 中最重要的字段：

| 字段 | 含义 |
|---|---|
| `frame_id` | 相机帧编号 |
| `radar_cycle_id` | 匹配的雷达测量周期 |
| `delta_ns` | 校正后雷达时间减去相机时间 |
| `abs_delta_ms` | 时间差绝对值，单位毫秒 |
| `window_cycle_ids` | 指定窗口内的全部雷达周期 |
| `status` | `matched`、`outside_tolerance` 或 `no_radar` |

## 4. 比较校正前后的结果

使用时钟锚点校正：

```powershell
python scripts/alignment/time_alignment.py --session data/sessions/simulated_demo --output data/sessions/simulated_demo/derived/corrected
```

关闭时钟校正，生成对照组：

```powershell
python scripts/alignment/time_alignment.py --session data/sessions/simulated_demo --output data/sessions/simulated_demo/derived/uncorrected --without-clock-correction
```

分别打开两个目录中的 `alignment_report.json`，比较 `match_rate`、
`mean_abs_delta_ms` 和 `p95_abs_delta_ms`。模拟报告还包含
`simulation_reference`：它使用模拟器掌握的真实事件时间检查是否配到了正确周期。
真实采集没有这个“标准答案”，因此不会生成该指标。

注意：未校正组有时会得到更高的表面匹配率，因为它可能错配到相邻雷达周期。
所以不能只看 `match_rate`，还要结合参考误差、空间投影和人工抽查判断。

## 5. 调整模拟条件

下面的命令模拟 30 秒数据、50 毫秒固定偏移、80 ppm 漂移和 5% 丢帧：

```powershell
python scripts/alignment/simulate_session.py --output data/sessions/test_30s --duration 30 --radar-offset-ms 50 --radar-drift-ppm 80 --drop-rate 0.05
```

调整最大允许匹配时间差和聚合窗口：

```powershell
python scripts/alignment/time_alignment.py --session data/sessions/test_30s --max-delta-ms 50 --window-ms 100
```

## 6. 将来接入真实数据

真实采集程序应按同一结构保存数据：

```text
session_name/
├── session_manifest.json
├── clock_anchors.csv
├── camera/
│   ├── camera_frames.csv
│   └── frames/
└── radar/
    ├── radar_cycles.csv
    └── radar_targets.csv
```

要求如下：

1. 所有时间戳统一使用整数纳秒，字段名以 `_timestamp_ns` 结尾。
2. 原始设备时间和电脑接收时间必须分别保存，不能互相覆盖。
3. 一个雷达测量周期只写一行 `radar_cycles.csv`，周期内目标写入 `radar_targets.csv`。
4. 原始数据只读保存；时间配准结果写入 `derived`，不要覆盖原始记录。
5. 没有可靠时钟锚点时，可以先使用主机接收时间做基线，但报告中必须注明。

### 现有工具（2026-11-03）

- `scripts/acquisition/camera_recorder.py`：生成 `camera/camera_frames.csv`（`host_timestamp_ns` 为主机收到解码帧的时间，`source_timestamp_ns` 暂留空）和 `camera/frames/`。
- `scripts/alignment/radar_log_to_session.py`：把雷达日志转为 `radar/radar_cycles.csv`（周期首个目标的主机接收时间、设备时间、`meas_counter`、目标数、周期内接收跨度）与 `radar/radar_targets.csv`，并写清单。默认两路的 `match_timestamp_column` 都是 `host_timestamp_ns`；`--match-column source_timestamp_ns` 改用雷达设备时间，此时必须提供 `clock_anchors.csv`。
- `radar_cycles.csv` 的 `host_spread_ms` 若接近雷达周期，说明采集端积压，主机时间滞后，应先排查采集再配准；采集时加 `--quiet` 关闭逐目标打印通常可以缓解。
- 转换统一解码前的旧日志时，会自动剔除 0xCC 补齐槽产生的假目标，并在输出的 `removed_padding_rows` 中给出数量。

主机接收时间基线的局限：相机侧包含编码、网络和解码延迟（RTSP 常见 100–300 ms），雷达侧延迟通常更短，两者差值不会被自动消除。可以在场景中安排一个突然开始运动的目标，在 `aligned_targets.csv` 与图像中比较运动起点，估计固定延迟差。

## 7. 当前不能离线完成的部分

- 验证 RTSP 和 CANFD 设备的真实延迟；
- 获取真实相机-雷达时钟锚点；
- 完成真实外参标定和雷达投影检查；
- 证明配准后目标检测精度提高；
- 测量船载平台上的运行时间、内存和功耗。

这些工作需要设备、同步采集数据或人工标注，当前代码不会虚构其结果。
