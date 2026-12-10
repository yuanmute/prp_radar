# SR75 雷达与相机配准项目

> **说明**：本仓库为去除隐私与本机内容后的发布版。文中提到的 `archive/`（历史工程、整理前备份、清单）、`docs/FILE_INVENTORY.csv` 和 `data/raw/camera_videos/` 下的视频只保存在本地，未上传（另有 `data/raw/radar_logs/20250714_153938_radar_log.csv` 因超过 GitHub 100MB 限制也未上传）；相机地址等已替换为占位符，运行前请换成实际值。

本工程围绕毫米波雷达与 RTSP 相机的数据采集、时间配准、相机标定和目标投影展开，为后续雷达与视觉目标检测融合准备可靠的数据。设备型号依据随附的 SR75 通信协议判断；实际设备的型号、固件与输出模式仍需接入时确认。原说明同时提到数据集转换、训练和船载平台评估，这些属于后续方向，当前目录中尚无融合训练或船载部署程序。

整理完成日期：2026-10-02；2026-11-10 做了一轮代码与文档改进（见文末“更新记录”）。所有命令都在本仓库根目录运行。

## 快速开始

需要 Python 3.10 及以上（USB CANFD 采集只支持 Windows 64 位 Python）。

```powershell
git clone https://github.com/yuanmute/prp_radar.git
cd prp_radar
python -B -m unittest discover -s tests -v          # 离线自检，不需要任何设备
python -m pip install -r requirements.txt           # 仅相机、标定、检测脚本需要
```

相机地址不写进代码。用到相机的脚本都接受 `--url`，不传时读取环境变量 `RTSP_URL`：

```powershell
$env:RTSP_URL = "rtsp://<用户名>:<密码>@<相机IP>:554/<码流路径>"
```

| 想做的事 | 命令 | 需要的设备 |
|---|---|---|
| 生成模拟会话并配准 | `python scripts/alignment/simulate_session.py`，再 `python scripts/alignment/time_alignment.py --session data/sessions/simulated_demo` | 无 |
| USB 采集雷达点云 | `python scripts/acquisition/radar_demo.py --duration 120 --quiet` | 雷达 + USBCANFD 适配器 |
| UDP 采集雷达点云 | `python scripts/acquisition/udp_receiver.py --duration 120 --quiet` | 雷达 + ZQWL 网关 |
| 逐帧录制相机 | `python scripts/acquisition/camera_recorder.py --session data/sessions/S1 --duration 120` | RTSP 相机 |
| 雷达日志转会话 | `python scripts/alignment/radar_log_to_session.py <日志.csv> --session data/sessions/S1` | 无 |
| 采集标定图像 | `python scripts/calibration/capture_calibration.py --mode intrinsic --count 20` | RTSP 相机 + 棋盘格 |
| 计算相机内参 | `python scripts/calibration/calibrate_intrinsic.py --square 18 --demo` | 无（用已采图像） |
| 求雷达到相机外参 | `python scripts/calibration/calibrate_joint.py --radar --image <图> --pointcloud <雷达CSV> --verify` | 无（用已采数据） |
| 离线筛选雷达可信点 | `python scripts/calibration/radar_calib_filter.py <日志.csv>` | 无 |
| YOLO 检测 | `python scripts/detection/detection_test.py --show` | RTSP 相机 |

每个脚本都支持 `--help` 查看全部参数。采集脚本按 Ctrl+C 可随时结束，设备和文件会正常关闭；没有收到数据时不会留下空日志。

## 目录用途

```text
prp_radar/
├── README.md                    项目入口与运行方法
├── requirements.txt             相机标定、YOLO 检测所需依赖
├── scripts/
│   ├── acquisition/             USB/CANFD、UDP 雷达采集，相机逐帧录制
│   ├── calibration/             标定图像采集、内外参及雷达筛选
│   ├── alignment/               模拟会话与离线时间配准
│   └── detection/               RTSP 视频与 YOLO 检测
├── data/
│   ├── raw/radar_logs/          7 份含观测数据的历史雷达日志
│   ├── raw/camera_videos/       1 段可读取的历史检测视频
│   ├── processed/radar_filter/  2 份历史筛选结果
│   ├── sessions/               标准采集会话与会话内的派生结果
│   └── calibration/            将来保存标定图像与内外参
├── models/                     YOLO 权重
├── vendor/canfd/               CANFD DLL 与厂商样例
├── assets/calibration/         可打印棋盘格
├── docs/                       文件说明、操作指南和硬件资料
├── tests/                      不需要设备的自动化测试
└── archive/                    历史工程、空日志、缓存及整理前备份（仅本地，未上传）
```

- [每个文件的作用](docs/FILE_GUIDE.md)
- [逐文件清单：原位置、新位置、用途与完整性](docs/FILE_INVENTORY.csv)
- [离线时间配准操作指南](docs/OFFLINE_ALIGNMENT_GUIDE.md)
- [标定操作与当前限制](docs/CALIBRATION_GUIDE.md)
- [接下来应该做什么](docs/NEXT_STEPS.md)

## 当前可以确认的进度

离线时间配准具备可运行的模拟器、质量报告和自动化测试（全部 49 项测试，2026-11-10）。真实会话的录制与转换工具见下文“采集真实同步会话”。雷达报文解码已统一到 `scripts/acquisition/sr75_protocol.py`，并有 13 项按协议例帧编写的测试（2026-10-29）。保留的 `data/sessions/validation_demo` 包含 295 个模拟相机帧、99 个雷达周期和 297 条目标记录；这是模拟数据。

有效历史文件中有 7 份雷达日志、1 段视频和 2 份筛选 CSV。另一个 AVI 的容器记录为 0 帧，已归档保留。视频与雷达日志的采集日期不同，且没有逐帧同步时间记录，因此这些文件不能直接组成已同步的融合数据集。

当前没有真实的 `intrinsics.json`、`extrinsics.json` 或标准格式的真实同步会话。`capture_calibration.py` 的联合模式保存的是图像、时间日志及雷达 CSV 占位文件，尚未接入真实雷达。`radar_demo_calib.py` 内的偏航、平移参数来自历史场景，也不是相机与雷达的外参。

## 无设备时先运行

离线模拟和时间配准只使用 Python 标准库；代码需要 Python 3.10 或更高，本次使用 Python 3.12.10 验证。

```powershell
cd <项目根目录>
python scripts/alignment/simulate_session.py --output data/sessions/simulated_demo
python scripts/alignment/time_alignment.py --session data/sessions/simulated_demo
python -B -m unittest discover -s tests -v
```

也可以直接对已保留的会话运行配准。显式指定新输出目录，以保留原有校正前后报告：

```powershell
python scripts/alignment/time_alignment.py --session data/sessions/validation_demo --output data/sessions/validation_demo/derived/time_alignment
```

## 采集真实同步会话（2026-11-03 新增）

相机和雷达接在**同一台电脑**上同时录制，两路都记录主机接收时间（Unix 纳秒），因此不需要时钟锚点就能配准。建议 1–3 分钟、同时包含静止和移动目标。在两个终端里同时启动：

```powershell
# 终端 1：相机逐帧录制到会话目录（需要 opencv-python）
python scripts/acquisition/camera_recorder.py --url <RTSP地址> --session data/sessions/S1 --duration 120
# 终端 2：雷达采集（UDP 网关；USB 适配器用 radar_demo.py --duration 120 --quiet）
python scripts/acquisition/udp_receiver.py --duration 120 --quiet
```

录完后把雷达日志转换进同一会话，再做时间配准：

```powershell
python scripts/alignment/radar_log_to_session.py data/raw/radar_logs/<日志>.csv --session data/sessions/S1
python scripts/alignment/time_alignment.py --session data/sessions/S1
```

`--quiet` 关闭逐目标打印：目标多时控制台输出会拖慢采集、使主机时间滞后，正式录制建议加上。

转换器按 `meas_counter` 划分测量周期（旧日志没有该列时按 `cluster_id` 重新从小编号开始划分），自动剔除旧日志中由 0xCC 补齐槽产生的假目标，并对旧解码日志、毫秒精度时间和采集端积压给出警告。主机接收时间包含相机编码/网络/解码延迟与雷达传输延迟，两者的固定差值需用运动目标另行确认，详见 [离线指南](docs/OFFLINE_ALIGNMENT_GUIDE.md)。

## 相机标定与检测

需要相机或实际图像时，使用以下依赖：

```powershell
python -m pip install -r requirements.txt
```

内参图像采集和标定示例：

```powershell
python scripts/calibration/capture_calibration.py --mode intrinsic --count 20 --pattern 9x6
python scripts/calibration/calibrate_intrinsic.py --pattern 9x6 --square 18 --demo
```

外参求解（手动选点，至少 4 组、建议 6 组以上对应点）见 [标定说明](docs/CALIBRATION_GUIDE.md)。选过的对应点会保存为 `extrinsics_points.csv`，可用 `--points` 直接重新求解。

项目自带棋盘格为 **9×6 内角点、18 mm 方格**，打印时使用 100% 实际尺寸并用尺子核实。`calibrate_intrinsic.py` 的 `--square` 默认值已改为 18；若打印实测尺寸不同，请传入实测值。

RTSP 检测入口为 `scripts/detection/detection_test.py`，默认读取 `models/yolov8n.pt`（`--model` 可换），标注视频默认存入 `data/raw/camera_videos/`；不加参数时无窗口处理约 100 帧后退出，`--show` 显示窗口，`--max-frames 0` 不限帧数。USB 和 UDP 采集入口见文件说明，采集输出集中在 `data/`。

## 常见问题

- **提示“RTSP 地址仍是占位符”**：用 `--url` 或环境变量 `RTSP_URL` 提供实际地址。日志、报错和 `camera_meta.json` 都不会带出账号密码。
- **USB 采集提示无法加载 DLL**：`vendor/canfd/ControlCANFD.dll` 是 64 位，需要 64 位 Python，并安装适配器驱动。
- **USB 采集提示打开设备失败**：检查 USB 连接，关闭占用适配器的其他程序（如厂商上位机）。
- **采集结束提示“没有收到目标数据”**：查看是否打印过 `[雷达状态]`。若输出模式不是 cluster，需要把雷达配置为点云输出；什么都没打印则检查接线、波特率（1 M / 4 M）或网关的目标端口。
- **UDP 提示端口被占用**：换 `--port`，并同步修改网关的目标端口。
- **转换日志时警告周期内接收时间跨度过大**：采集端积压，重新录制并加 `--quiet`。

## 整理与恢复记录

所有原有文件均保留。26 份空日志移入 `archive/empty_recordings/`，1 个 0 帧视频移入 `archive/empty_videos/`；旧样例工程连同 `.git`、未提交修改、`.venv` 和编辑器配置完整存入 `archive/legacy_workspace/`。旧虚拟环境作为历史材料保留，移动后的路径不作为正式运行环境使用。

工程已调整目录、导入、DLL/模型定位及默认输出路径；正式工程的 13 份 Python 代码开头均有中文文件作用和重要函数说明。雷达解码和标定算法保留原逻辑。修改过的原文件有整理前备份，历史工程中提取的独有工具也保留原始版本。

`archive/manifests/reorganization_manifest.json` 保存全部 8,474 个原文件的路径和 SHA-256；`archive/manifests/verification_report.json` 记录整理后的完整性与运行验证。逐文件清单中可以查到每个原文件现在位于哪里，以及修改过的文件对应的原始副本位置。

## 更新记录

**2026-11-10**

- 修复：`calibrate_joint.py` 在只有 4–5 个不共面对应点时直接报错（现用 EPnP 取初值再 LM 精化）；验证投影时若图像不是 `.png`/`.jpg` 会覆盖原图；RTSP 连接失败的报错会带出账号密码；带对齐空格表头的历史筛选 CSV 无法被标定工具读取；一帧长度异常的报文会中断整段采集。
- 结构：USB 采集的 DLL 封装抽到 `scripts/acquisition/zlg_canfd.py`，两份 USB 脚本不再各自维护一套结构体；所有采集脚本改为 `main()` 入口，导入模块时不再打开设备或创建文件，没有数据时不留空日志。
- 使用：采集脚本增加 `--quiet`；`radar_demo_calib.py` 的筛选与补偿参数可用命令行覆盖；`detection_test.py` 增加命令行参数；相机地址支持环境变量 `RTSP_URL`；`calibrate_joint.py` 保存并可复用对应点；转换雷达日志时自动剔除旧日志的补齐假目标。
- 测试：新增 `tests/test_acquisition_tools.py`、`tests/test_calibration_tools.py`，共 49 项，仍不需要任何设备。USB 链路用替身 DLL 验证，尚未接真实雷达运行。
