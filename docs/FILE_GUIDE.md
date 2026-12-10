# 文件作用与分类说明

> **说明**：本仓库为去除隐私与本机内容后的发布版。文中提到的 `archive/`（历史工程、整理前备份、清单）、`docs/FILE_INVENTORY.csv` 和 `data/raw/camera_videos/` 下的视频只保存在本地，未上传；相机地址等已替换为占位符，运行前请换成实际值。

本说明以 `radar_camera_project/` 为路径起点。先说明所有正式项目文件，再列出历史数据与归档内容。相同用途的 295 张模拟图像和历史虚拟环境内部文件在此按用途归组；[逐文件清单](FILE_INVENTORY.csv) 对包括它们在内的每个文件单独列出路径、作用、原位置和完整性信息。

## 一、雷达采集

| 文件 | 具体作用 | 当前状态 |
|---|---|---|
| [radar_demo.py](../scripts/acquisition/radar_demo.py) | 通过 USB CANFD 适配器与 DLL 接收雷达帧，解析目标并写入 `data/raw/radar_logs/`。 | 设备采集入口；解码已改用共用的 `sr75_protocol.py`，CSV 追加周期计数、雷达 ID、设备时间和主机纳秒时间；`--duration` 指定采集时长，`--quiet` 关闭逐目标打印。 |
| [udp_receiver.py](../scripts/acquisition/udp_receiver.py) | 监听 UDP 4000 端口，接收 CANFD 网关转发的数据，解析目标并保存雷达日志。 | 另一条采集链路；与 USB 共用 `sr75_protocol.py`，相同报文输出一致，CSV 记录网关时间；支持 `--port`、`--duration`、`--quiet`；拆包函数 `iter_canfd_frames` 有单元测试。 |
| [sr75_protocol.py](../scripts/acquisition/sr75_protocol.py) | SR75 协议 8.0 的统一解码：0x201 输出模式、0x600 状态、0x701 点云与轨迹（两帧拼接）、雷达 ID 偏移、跳过 CANFD 0xCC 补齐槽。 | 纯标准库，不访问硬件；由 `tests/test_sr75_protocol.py` 用协议例帧验证。采集脚本目前只记录点云模式，检测到轨迹模式时给出警告且不写入。 |
| [zlg_canfd.py](../scripts/acquisition/zlg_canfd.py) | USB CANFD 适配器 DLL 的 ctypes 封装：结构体定义、打开设备、设置波特率、初始化通道、收帧和关闭，供两份 USB 采集脚本共用。 | 2026-11-10 从采集脚本中抽出；用替身 DLL 测试初始化顺序和失败时的资源释放，尚未接真实适配器运行。 |
| [camera_recorder.py](../scripts/acquisition/camera_recorder.py) | 从 RTSP 相机逐帧录制图像，后台线程取帧并立即记录主机纳秒时间，生成会话的 `camera/camera_frames.csv` 与 `camera_meta.json`。 | 2026-11-03 新增；帧表格式由 `tests/test_session_tools.py` 验证，尚未接真实相机运行。 |
| [radar_demo_calib.py](../scripts/acquisition/radar_demo_calib.py) | 在 USB 接收基础上按距离、RCS、横向范围筛选，再施加历史平面偏航/平移修正；分别保存原始和处理 CSV。 | 从旧工程提取；默认参数来自历史 10 m 场景，可用 `--ref-dist`、`--rcs-min`、`--yaw-deg` 等覆盖，换场景需要重标，不是相机与雷达外参。 |

三份雷达采集脚本均会访问设备或监听网络，但只在运行 `main()` 时才打开设备，导入模块不会产生任何副作用；没有收到目标时不生成日志文件。用替身 DLL（USB）和本机 UDP 包（UDP）跑通了两条链路，相同例帧输出一致；尚未接真实雷达验证。

## 二、相机标定与雷达筛选

| 文件 | 具体作用 | 当前状态 |
|---|---|---|
| [capture_calibration.py](../scripts/calibration/capture_calibration.py) | 从 RTSP 流采集棋盘格图像；联合模式保存图像、时间日志和雷达 CSV 占位文件。 | 联合模式尚未读取真实雷达；不能把占位文件当作已配对数据。 |
| [calibrate_intrinsic.py](../scripts/calibration/calibrate_intrinsic.py) | 检测棋盘格角点，计算相机矩阵和畸变，保存内参并展示去畸变对照。 | 误差为每点 RMS（像素）；`--square` 默认 18 mm，与自带模板一致。 |
| [calibrate_joint.py](../scripts/calibration/calibrate_joint.py) | 通过手动 3D–2D 对应或稠密 LiDAR 棋盘格方法求解外参、保存并展示投影。 | 毫米波雷达用 `--radar --method point_matching`；去畸变选点与求解已统一用 new_K、零畸变；4–5 个对应点不再报错；对应点自动保存，可用 `--points` 复用或合并多组数据。 |
| [radar_calib_filter.py](../scripts/calibration/radar_calib_filter.py) | 离线读取雷达 CSV，按 RCS、角度和距离峰值筛选目标，输出统计及安装补偿建议。 | 从旧工程提取；结果默认写入 `data/processed/radar_filter/`，可用 `--output` 指定新文件。 |
| [utils.py](../scripts/calibration/utils.py) | 共用 RTSP 连接、JSON 读写、棋盘格角点、雷达 CSV 读取、坐标投影及叠加显示。 | 供同目录三个相机标定脚本调用；雷达 CSV 读取兼容带对齐空格的历史表头。 |

操作和限制详见 [标定说明](CALIBRATION_GUIDE.md)。

## 三、离线时间配准

| 文件 | 具体作用 | 当前状态 |
|---|---|---|
| [simulate_session.py](../scripts/alignment/simulate_session.py) | 生成已知时钟偏移、漂移和丢帧的模拟会话，保存图像、时间表、雷达目标和标准答案。 | 不访问硬件；默认写入 `data/sessions/simulated_demo/`。 |
| [radar_log_to_session.py](../scripts/alignment/radar_log_to_session.py) | 把采集脚本的雷达日志转成会话格式：按测量周期生成 `radar_cycles.csv`、`radar_targets.csv`，写入/更新 `session_manifest.json`，并检查旧解码、时间精度和采集积压。 | 2026-11-03 新增；已用全部历史日志试转换，与相机帧表联合跑通配准测试。 |
| [time_alignment.py](../scripts/alignment/time_alignment.py) | 根据时钟锚点拟合偏移/漂移，按最近周期和窗口配对图像与雷达，展开目标并输出报告。 | 离线算法入口；默认把派生结果写入所选会话的 `derived/time_alignment/`。 |
| [test_time_alignment.py](../tests/test_time_alignment.py) | 验证固定偏移、时钟漂移、超过时间阈值、没有雷达记录，以及模拟会话的完整输出。 | 5 项现有测试已在新目录通过。 |
| [test_sr75_protocol.py](../tests/test_sr75_protocol.py) | 用协议例帧验证点云/轨迹/状态帧解码、信号量程、字段不重叠、0xCC 补齐跳过、雷达 ID 偏移和输出模式检测。 | 13 项测试通过。 |
| [test_session_tools.py](../tests/test_session_tools.py) | 验证分周期规则、新旧日志转换与警告、相机帧表、URL 脱敏，以及转换结果与相机帧表一起跑通时间配准。 | 8 项测试通过。 |
| [test_acquisition_tools.py](../tests/test_acquisition_tools.py) | 验证网关包拆帧、USB 通道的初始化与资源释放（替身 DLL）、两份 USB 脚本生成的 CSV、筛选与补偿公式、坏帧不中断采集、无数据不留空日志。 | 15 项测试通过。 |
| [test_calibration_tools.py](../tests/test_calibration_tools.py) | 验证雷达 CSV 读取、URL 脱敏、棋盘格规格解析，以及用合成数据检查外参求解（4 点到多点）和对应点保存/读取。 | 8 项测试通过；未安装 opencv-python 时自动跳过。 |

操作详见 [离线指南](OFFLINE_ALIGNMENT_GUIDE.md)。

## 四、视觉检测、模型与硬件材料

| 文件 | 具体作用 |
|---|---|
| [detection_test.py](../scripts/detection/detection_test.py) | 加载本地 YOLO 权重，从 RTSP 视频做目标检测和标注视频保存；默认无窗口运行约 100 帧，可用 `--show`、`--max-frames`、`--frequency`、`--model` 调整。尚未输出结构化检测框表，也没有融合逻辑。 |
| [yolov8n.pt](../models/yolov8n.pt) | 检测脚本使用的本地 YOLOv8n 模型权重；作为原有二进制资源完整保留。 |
| [ControlCANFD.dll](../vendor/canfd/ControlCANFD.dll) | Windows CANFD 接口动态库，供 USB 雷达采集和厂商样例调用。与 Python 位数需要匹配。 |
| [cxcanfd_x64_v2.0.py](../vendor/canfd/cxcanfd_x64_v2.0.py) | 厂商 CAN/CANFD 收发、双通道和滤波样例，可用于接口连线自检；会发送测试帧，不是正式雷达采集程序。 |
| [cxcanfd_x64 样例说明 .docx](hardware/cxcanfd_x64%20样例说明%20.docx) | 创芯 USBCANFD 的 Python 64 位样例说明，包含环境、DLL 位数、双通道对接和收发示例。 |
| [SR75雷达通信协议_8.0(1).pdf](hardware/SR75雷达通信协议_8.0(1).pdf) | SR75 配置、状态、点云和轨迹的协议资料，包含位段、单位、量程及解析例帧；用于核验实际设备输出与采集脚本。 |
| [calibration_checkerboard_A4_9x6_18mm.svg](../assets/calibration/calibration_checkerboard_A4_9x6_18mm.svg) | 可打印 A4 棋盘格，9×6 内角点、18 mm 方格；用于相机内参标定。 |

## 五、项目入口与文档

| 文件 | 具体作用 |
|---|---|
| [README.md](../README.md) | 项目目标、分类后的目录、当前进度和新的运行入口。 |
| [requirements.txt](../requirements.txt) | 正式相机标定和视觉检测需要的 `opencv-python`、`numpy`、`ultralytics`；离线时间配准不依赖这些第三方库。 |
| [OFFLINE_ALIGNMENT_GUIDE.md](OFFLINE_ALIGNMENT_GUIDE.md) | 模拟数据生成、时间配准、报告解读及真实会话字段要求；已更新目录与命令。 |
| [CALIBRATION_GUIDE.md](CALIBRATION_GUIDE.md) | 使用现有标定板和标定脚本的方法，以及真实标定前仍需解决的问题。 |
| [NEXT_STEPS.md](NEXT_STEPS.md) | 根据项目证据安排后续工作，给出顺序、具体缺口与完成标志。 |
| [FILE_GUIDE.md](FILE_GUIDE.md) | 本文件，解释正式文件与各类历史材料的作用。 |
| [FILE_INVENTORY.csv](FILE_INVENTORY.csv) | 逐一登记每个正式与归档文件的作用、原位置、新位置、原始副本和 SHA-256。 |
| [reorganization_manifest.json](../archive/manifests/reorganization_manifest.json) | 移动前的原文件清单、SHA-256、大小、移动映射及旧工程提取记录，可用于回查和恢复。 |
| [verification_report.json](../archive/manifests/verification_report.json) | 原文件完整性、语法、现有测试及离线运行验证的记录；明确哪些硬件行为没有测试。 |

## 六、标准模拟会话中的每类文件

保留的会话位于 `data/sessions/validation_demo/`，共 307 个文件，其中 295 个为模拟 PGM 图像，其余 12 个文件如下。

| 会话内文件 | 具体作用 |
|---|---|
| `session_manifest.json` | 会话版本、编号、相机/雷达数据路径及时间字段选择，配准程序据此找到输入。 |
| `clock_anchors.csv` | 同一模拟真实时刻在相机与雷达时钟中的对应读数，供拟合固定偏移与漂移。 |
| `simulation_truth.json` | 模拟器记录的已知偏移、漂移和生成数量，真实采集没有这份标准答案。 |
| `camera/camera_frames.csv` | 295 个相机帧的编号、图像路径及时间戳，作为配准输入。 |
| `radar/radar_cycles.csv` | 99 个雷达周期的编号及时间戳，作为时间配准单位。 |
| `radar/radar_targets.csv` | 297 条雷达目标及所属周期，用于从周期匹配展开到目标匹配。 |
| `derived/corrected/matches.csv` | 使用时钟校正后，每个相机帧与雷达周期的匹配关系。 |
| `derived/corrected/aligned_targets.csv` | 校正后匹配周期中目标的逐帧展开表，可作为后续数据集转换输入。 |
| `derived/corrected/alignment_report.json` | 校正后的匹配率、时间差、时钟模型及模拟标准答案评价。 |
| `derived/uncorrected/matches.csv` | 关闭时钟校正的匹配关系，用于对照。 |
| `derived/uncorrected/aligned_targets.csv` | 关闭校正时的逐帧目标展开表，用于对照。 |
| `derived/uncorrected/alignment_report.json` | 关闭校正时的质量报告，用于辨别表面高匹配率和实际错配。 |

`camera/frames/frame_*.pgm` 中每个文件是一张模拟灰度帧，作用是检查文件组织和配对流程，不包含真实场景或训练标注。每一张的实际文件名都单独列在逐文件清单中。

## 七、历史归档的用途

| 位置或文件 | 具体作用与保留原因 |
|---|---|
| `archive/legacy_workspace/radar_demo.py`、`udp_receiver.py`、`detection_test.py` | 旧版本采集与检测代码，保留用于比较修改；正式入口在 `scripts/`。 |
| `archive/legacy_workspace/radar_demo_calib.py`、`radar_calib_filter.py` | 从旧工程提取的两个独有工具的原始版本。 |
| `archive/legacy_workspace/cxcanfd_x64_v2.0.py`、`ControlCANFD.dll`、厂商说明 DOCX | 旧工程自带样例与驱动资料，保留整份历史工程的依赖关系；当前正式资源在 `vendor/` 和 `docs/hardware/`。 |
| `archive/legacy_workspace/SR75雷达通信协议_8.0(1).pdf`、棋盘格 SVG | 协议与标定板的原位置副本，已把可用副本提取到正式分类。 |
| `archive/legacy_workspace/20260525_193942_radar_log.csv`、`20260525_203442_radar_log.csv` | 同名历史原始日志，表头和排版与正式 `data/raw/` 的文件不同，未合并或覆盖。 |
| `archive/legacy_workspace/*_radar_log_calib.csv` | 两份历史筛选结果的原始副本；其中一份含旧仓库未提交修改，已完整保留。 |
| `archive/legacy_workspace/test.ipynb` | Python 基础语法、字符串、文件和面向对象练习；不是雷达测试或项目验证。 |
| `archive/legacy_workspace/itheima.txt` | 上述练习的文本读写样例；不参与项目。 |
| `archive/legacy_workspace/pyproject.toml`、`uv.lock` | 旧练习环境的 Python/IPython 依赖声明和锁定记录，不包含当前相机和检测依赖，保留供历史回查。 |
| `archive/legacy_workspace/.gitignore` | 旧仓库的忽略规则，随仓库保留。 |
| `archive/legacy_workspace/.git/` | 旧仓库的分支、历史、索引、对象等版本信息，原内容完整保留。 |
| `archive/legacy_workspace/.venv/` | 旧虚拟环境的解释器启动器、库、缓存和发行元数据；保留供历史回查，移动后不作为正式运行环境。每个内部文件在清单中标明所属包或路径。 |
| `archive/legacy_workspace/.idea/` | 旧 IDE 项目、模块、VCS 和检查配置。 |
| `archive/legacy_workspace/.claude/` | 旧工程的本地 Agent 设置，原内容保留。 |
| `archive/empty_videos/output_20260610_163309.avi` | AVI 容器记录为 0 帧，实际无法读取图像；没有可用观测数据，归档保留原始文件。 |
| `archive/python_cache/root/`、`archive/python_cache/tests/` | 原有 Python 字节码缓存，正式源码运行时可自行重建，因此归档。 |
| `archive/temporary_documents/~$canfd 样例说明 .docx` | Word 临时锁文件，不是可阅读的厂商说明，归档保留。 |
| `archive/organization_originals/README.md` | 整理前的项目说明，用于回查原有信息。 |
| `archive/organization_originals/scripts/`、`docs/`、`tests/`、`vendor/` | 对本次修改过的原文件保存的逐文件备份，用于比较或恢复原始内容。 |

归档材料没有被删除。正式项目所需文件位于 `scripts/`、`data/`、`models/`、`vendor/`、`assets/`、`docs/` 和 `tests/`。


## 八、每份有效雷达日志

这些 CSV 记录的是历史雷达目标和接收时间，由修复前的解码生成：

- 2026 年的 5 份来自旧 USB 解码，速度（按 0.25/-128 换算）、高度、动态属性均错误；距离、横向距离、RCS 正确。速度可由 `v_true = (v_old + 128) / 5 - 16` 还原，高度丢失 1 位无法还原。
- 2025 年的日志来自旧 UDP 解码，速度和高度正确，动态属性与类别错误。
- 所有日志都把 CANFD 的 0xCC 补齐槽当成目标写入（`cluster_id = 204`、`dist_long = 227.65`），使用前应剔除。

| 文件 | 目标记录数 | 首条接收时间 | 最后接收时间 |
|---|---:|---|---|
| [20250714_153938_radar_log.csv](../data/raw/radar_logs/20250714_153938_radar_log.csv) | 1,221,823 | 2025-07-14 15:39:39.000 | 2025-07-14 16:21:47.646 |
| [20250714_162208_radar_log.csv](../data/raw/radar_logs/20250714_162208_radar_log.csv) | 66,936 | 2025-07-14 16:22:08.513 | 2025-07-14 16:23:01.721 |
| [20260521_192116_radar_log.csv](../data/raw/radar_logs/20260521_192116_radar_log.csv) | 5,715 | 2026-05-21 19:21:43.793 | 2026-05-21 19:21:53.730 |
| [20260525_191757_radar_log.csv](../data/raw/radar_logs/20260525_191757_radar_log.csv) | 7,841 | 2026-05-25 19:17:57.987 | 2026-05-25 19:18:07.897 |
| [20260525_193942_radar_log.csv](../data/raw/radar_logs/20260525_193942_radar_log.csv) | 30,423 | 2026-05-25 19:39:42.508 | 2026-05-25 19:39:52.456 |
| [20260525_203420_radar_log.csv](../data/raw/radar_logs/20260525_203420_radar_log.csv) | 7,762 | 2026-05-25 20:34:20.208 | 2026-05-25 20:34:24.849 |
| [20260525_203442_radar_log.csv](../data/raw/radar_logs/20260525_203442_radar_log.csv) | 27,155 | 2026-05-25 20:34:42.319 | 2026-05-25 20:34:52.311 |

## 九、每段历史视频

有效视频是原 RTSP 检测脚本保存的标注视频，不附逐帧采集时间表。文件日期与历史雷达日志不一致，不能直接构成同步配对。原有的另一个 AVI 为 0 帧文件，已归档。

| 文件 | 帧数 | 分辨率 | 容器记录 FPS | 当前用途 |
|---|---:|---|---:|---|
| [output_20260610_163628.avi](../data/raw/camera_videos/output_20260610_163628.avi) | 49 | 3072×2048 | 20.00 | 可读取的历史检测视频，用于相机检测结果回查。 |
| [output_20260610_163309.avi](../archive/empty_videos/output_20260610_163309.avi) | 0 | 3072×2048 | 20.00 | 0 帧，无法读取图像；仅作采集尝试历史归档。 |

## 十、每份历史雷达筛选结果

这些文件从旧工程提取，用于回查历史筛选过程，不是相机与雷达的外参结果。原文件表头包含对齐空格，读取时应去掉空白，原始文件未改写。

| 文件 | 筛选目标数 | 具体作用 |
|---|---:|---|
| [20260525_193942_radar_log_calib.csv](../data/processed/radar_filter/20260525_193942_radar_log_calib.csv) | 801 | 对应同名雷达日志的历史可信目标筛选样本。 |
| [20260525_203442_radar_log_calib.csv](../data/processed/radar_filter/20260525_203442_radar_log_calib.csv) | 14 | 对应同名雷达日志的历史可信目标筛选样本。 |

## 十一、逐份空日志

这些文件没有目标观测数据，统一移入 `archive/empty_recordings/`，保留采集尝试记录。

| 文件 | 状态与作用 |
|---|---|
| 20260521_185537_radar_log.csv | 0 字节，没有采集数据；仅作历史记录。 |
| 20260521_191400_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |
| 20260521_191500_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |
| 20260521_191636_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |
| 20260521_191711_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |
| 20260521_191730_radar_log.csv | 0 字节，没有采集数据；仅作历史记录。 |
| 20260525_184348_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |
| 20260525_184355_radar_log.csv | 0 字节，没有采集数据；仅作历史记录。 |
| 20260525_190446_radar_log.csv | 0 字节，没有采集数据；仅作历史记录。 |
| 20260525_190553_radar_log.csv | 0 字节，没有采集数据；仅作历史记录。 |
| 20260525_190632_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |
| 20260525_190711_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |
| 20260525_190719_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |
| 20260525_190738_radar_log.csv | 0 字节，没有采集数据；仅作历史记录。 |
| 20260525_190832_radar_log.csv | 0 字节，没有采集数据；仅作历史记录。 |
| 20260525_191645_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |
| 20260525_202709_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |
| 20260525_202737_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |
| 20260525_202752_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |
| 20260525_202935_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |
| 20260525_202949_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |
| 20260525_203050_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |
| 20260525_203100_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |
| 20260525_203137_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |
| 20260525_203215_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |
| 20260525_203403_radar_log.csv | 只有表头，没有目标数据；仅作历史记录。 |

## 十二、整理后的验证

全部 **8,474 个原文件**均通过 SHA-256 核对：8,462 个原文件内容未改变，12 个需要更新路径、导入或增加文件说明的原文件保留了字节完全一致的原始副本。

现有 5 项自动化测试通过；13 个正式 Python 文件语法检查通过；6 个命令行入口帮助可用。模拟生成、移动后的会话配准和雷达筛选输出均通过运行验证，校正前后报告与整理前结果完全一致。有效视频可读取；归档视频的 AVI 头明确记录为 0 帧。

正式工程的 13 份 Python 代码已在文件开头加入中文用途与重要函数说明，原代码正文按字节保留，语法树保持一致。

以上为 2026-10-02 整理时的验证记录。截至 2026-11-10，自动化测试共 49 项全部通过，12 个命令行入口的 `--help` 均可用，正式 Python 文件为 15 份。

历次验证都没有连接真实硬件，没有运行 YOLO 推理，没有生成真实标定或融合检测结果。
