# 相机与毫米波雷达标定操作说明

所有命令在 `<项目根目录>` 中运行。目录中还没有真实标定结果。相机地址用 `--url` 或环境变量 `RTSP_URL` 提供。

## 1. 先核实雷达解码

随附硬件资料为 [SR75 通信协议](hardware/SR75雷达通信协议_8.0(1).pdf)。其中 PDF 第 33–34 页，即文档印刷页码 30–31，给出点云 `0x701` 的表格和示例。

USB 与 UDP 两条采集链路已统一使用 `scripts/acquisition/sr75_protocol.py` 解码，并用协议例帧测试（例帧解出 26 m / -23.8 m / 9.45 m/s / 0 m）。这只说明代码与协议文档一致：接真实雷达后，仍应确认设备型号、固件，确认采集时打印的 `[雷达状态]` 输出模式为 cluster，并用已知距离的角反射器和已知速度的移动目标核对。2026-10-29 之前生成的历史日志解码有误，见 [文件说明](FILE_GUIDE.md) 第八节。

## 2. 标定板与内参图像

现有模板为 `assets/calibration/calibration_checkerboard_A4_9x6_18mm.svg`，规格是 A4、9×6 内角点、18 mm 方格。按 100% 实际尺寸打印，测量打印后的格边长，固定在平整板面上。

```powershell
python scripts/calibration/capture_calibration.py --mode intrinsic --count 20 --pattern 9x6
```

在相机实际使用的分辨率和焦距下采集 15–30 张覆盖不同画面位置、距离和倾角的图像。检测到棋盘格后按空格保存，按 `q` 退出。默认图像保存在 `data/calibration/intrinsic_images/`。

相机地址可显式指定：

```powershell
python scripts/calibration/capture_calibration.py --url "rtsp://<user>:<password>@<camera-ip>:554/<stream-path>" --mode intrinsic --count 20 --pattern 9x6
```

尖括号部分是占位符，运行时替换成实际地址；也可以先设置 `$env:RTSP_URL`，之后省略 `--url`。

## 3. 计算内参

```powershell
python scripts/calibration/calibrate_intrinsic.py --pattern 9x6 --square 18 --demo
```

默认输出 `data/calibration/intrinsics.json`，包含相机矩阵、畸变系数、图像尺寸及脚本统计的重投影误差。棋盘格尺寸按实测值传入；如果使用另一张 25 mm 方格模板，则应传入 `--square 25`。

脚本报告的是每点 RMS 重投影误差（像素），与 `cv2.calibrateCamera` 返回值同一口径，并逐张打印各图 RMS 以便剔除坏图（2026-11-03 修正，此前为 L2 范数除以点数，会低估误差）。“优秀/良好”阈值只针对参与求解的图像，仍应保留独立验证图像复核去畸变效果。

## 4. 准备雷达与图像对应关系

毫米波雷达输出稀疏目标，应使用可被两种传感器明确定位的目标，例如具有视觉定位标记的角反射器。联合采集模式当前仅提供组织材料的雏形：

```powershell
python scripts/calibration/capture_calibration.py --mode joint --count 10
```

输出为 `data/calibration/joint_data/images/`、`pointclouds/` 和 `sync_log.csv`。其中雷达 CSV 是占位文件，必须替换成真实、已确认时间对应的雷达记录。该模式保存的时间字符串精度和现有采集日志不足以直接构成纳秒级标准同步会话；正式采集应按离线指南中的会话字段保存。

雷达日志坐标约定沿用代码：`x=dist_long`、`y=dist_lat`、`z=height`，单位米。坐标轴方向和高度字段必须通过实际协议与安装方向确认。`radar_demo_calib.py` 的历史平面偏航/平移参数属于雷达安装补偿，不能作为相机与雷达的六自由度外参使用。

## 5. 外参工具的用途与限制

取得可靠图像、雷达坐标及相机内参后，使用以下入口进行手动对应：

```powershell
python scripts/calibration/calibrate_joint.py --radar --method point_matching --intrinsics data/calibration/intrinsics.json --image "实际配对图像.png" --pointcloud "实际雷达日志.csv" --output data/calibration/extrinsics.json --verify
```

操作步骤：

1. 窗口显示去畸变后的图像，用鼠标左键依次点击每个目标（如角反射器中心）；按 `r` 清空重选，按 `d` 结束选点，按 `q` 放弃。
2. 回到终端，按点击顺序为每个点输入雷达坐标 `dist_long,dist_lat,height`（米），例如 `5.0,-0.3,0.5` 表示前方 5 m、右侧 0.3 m、高 0.5 m。
3. 脚本求解并保存 `extrinsics.json`，同时把对应点存为同目录的 `extrinsics_points.csv`（列为 `x,y,z,u,v`，像素在去畸变图像上）。
4. 加 `--verify` 时，把雷达 CSV 中的点投影到图像上显示，并另存为 `<原图名>_projected.<扩展名>`，不会改动原图。

想改动个别点后重新求解，直接编辑对应点文件，再运行：

```powershell
python scripts/calibration/calibrate_joint.py --radar --points data/calibration/extrinsics_points.csv --image "实际配对图像.png" --output data/calibration/extrinsics.json
```

把多张图像上的对应点合并进同一个 `--points` 文件，就可以用多个位置的数据一起求解（前提是相机与雷达相对位置不变、图像分辨率相同）。

`--radar` 表示读取包含 `timestamp,dist_long,dist_lat,height` 的毫米波雷达 CSV；表头带对齐空格的历史筛选 CSV 也能直接读取。

对应点数量：最少 4 组，但 4 组只能得到一个解，选错点也发现不了；正式标定应使用 6 组以上，并分布在不同距离、方位和高度（全部共面或共线会使解不稳定）。选点在去畸变图像上进行，求解与投影统一使用去畸变相机矩阵和零畸变（2026-11-03 修正）；4–5 组不共面点会导致求解直接报错的问题已于 2026-11-10 修正。

仍存在的限制：交互选点一次只处理匹配到的第一组图像/雷达文件；3D 坐标靠手动输入；脚本报告的重投影误差只针对参与求解的点。因此结果必须用未参与求解的样本独立验证投影，才能当作可靠外参。

`board_based` 方法针对稠密 LiDAR 点云中的平面和棋盘格，不适合当前毫米波雷达的稀疏目标。当前毫米波雷达工作应采用 `--radar --method point_matching` 路线。

真实外参应保存方向明确的 `P_camera = R * P_radar + t`，其中平移单位与雷达点一致，并在未参与求解的样本中核验投影和误差。当前目录尚没有这样的真实结果。
