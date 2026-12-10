# 文件作用：为相机与传感器标定提供共用工具，包括 RTSP 连接、标定结果
# 读写、棋盘格角点、雷达日志读取以及三维点投影和图像叠加。
#
# 重要函数：
# - connect_rtsp(url, retry, delay)：按重试次数和间隔打开 RTSP，返回已连接的
#   VideoCapture，失败时抛出异常。
# - get_video_info(cap)：读取并返回视频宽度、高度和流报告的 FPS。
# - save_intrinsics(...) / load_intrinsics(filepath)：保存或读取相机矩阵、畸变、
#   误差和图像尺寸；读取时恢复 NumPy 数组。
# - save_extrinsics(...) / load_extrinsics(filepath)：保存或读取旋转、平移和误差。
# - project_lidar_to_image(K, R, t, lidar_points_3d)：先将传感器点变换到相机坐标，
#   保留相机前方的点，再投影；返回像素、深度及原点数组的前方点掩码。
# - draw_projected_points(image, pixels, depths, max_depth, radius)：按深度为投影
#   点着色，只在图像范围内绘制并返回叠加图。
# - redact_url(url)：去掉 RTSP 地址中的账号密码，供日志和报错使用。
# - parse_pattern(text)：把 "9x6" 解析为 (列, 行)，作为命令行参数类型。
# - find_corners(image, pattern_size, refine)：检测棋盘格内角点，可进行亚像素
#   精化；未检测到时返回 None。
# - object_points(pattern_size, square_size)：按棋盘格规格和格边长生成平面
#   三维角点网格，长度单位与 square_size 一致。
# - load_radar_targets_csv(filepath, time_window, reference_timestamp)：读取雷达
#   日志，可按参考时刻筛选；按现有映射返回米制三维点、时间字符串和元数据。
# - load_radar_csv_as_pointcloud(...)：调用雷达日志读取器，只返回三维点数组，
#   便于供联合标定的点云接口使用。
#
# 本模块提供函数；雷达坐标映射为 x=dist_long、y=dist_lat、z=height。

"""
Calibration utilities: RTSP connection, file I/O, visualization helpers.
"""
import argparse
import csv
import json
import os
import time
from datetime import datetime

import cv2
import numpy as np


# ── RTSP helpers ──────────────────────────────────────────────────

RTSP_URL_PLACEHOLDER = "rtsp://<user>:<password>@<camera-ip>:554/<stream-path>"
# 实际地址通过命令行 --url 或环境变量 RTSP_URL 提供，不写进代码
RTSP_URL = os.environ.get("RTSP_URL", RTSP_URL_PLACEHOLDER)


def redact_url(url):
    """去掉 URL 中的用户名和密码，用于日志与报错。"""
    if "://" not in url:
        return url
    scheme, rest = url.split("://", 1)
    authority, slash, path = rest.partition("/")
    return f"{scheme}://{authority.rsplit('@', 1)[-1]}{slash}{path}"


def connect_rtsp(url=RTSP_URL, retry=5, delay=2):
    """Connect to RTSP stream with retry logic."""
    if "<" in url:
        raise ValueError("RTSP 地址仍是占位符：请用 --url 或环境变量 RTSP_URL 提供实际相机地址")
    shown = redact_url(url)
    print(f"Connecting to RTSP: {shown}")
    for attempt in range(retry):
        cap = cv2.VideoCapture(url)
        if cap.isOpened():
            print(f"Connected (attempt {attempt+1}/{retry})")
            return cap
        cap.release()
        print(f"Failed (attempt {attempt+1}/{retry}), retry in {delay}s...")
        time.sleep(delay)
    # 报错信息同样不能带出账号密码
    raise RuntimeError(f"Cannot connect to {shown} after {retry} attempts")


def get_video_info(cap):
    """Return (width, height, fps) from a VideoCapture."""
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = cap.get(cv2.CAP_PROP_FPS)
    print(f"Video: {w}x{h}, FPS={fps:.1f}")
    return w, h, fps


# ── Calibration file I/O ─────────────────────────────────────────

def save_intrinsics(filepath, K, dist, reprojection_error, image_size):
    """Save intrinsic calibration results to JSON."""
    data = {
        "camera_matrix": K.tolist(),
        "distortion_coefficients": dist.tolist(),
        "reprojection_error": reprojection_error,
        "image_size": list(image_size),
    }
    with open(filepath, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
    print(f"Intrinsics saved to {filepath}")


def load_intrinsics(filepath):
    """Load intrinsic calibration from JSON."""
    with open(filepath, "r", encoding="utf-8") as f:
        data = json.load(f)
    K = np.array(data["camera_matrix"])
    dist = np.array(data["distortion_coefficients"])
    error = data["reprojection_error"]
    size = tuple(data["image_size"])
    print(f"Intrinsics loaded from {filepath}, reprojection_error={error:.4f}")
    return K, dist, error, size


def save_extrinsics(filepath, R, t, reprojection_error):
    """Save extrinsic (joint) calibration results to JSON."""
    data = {
        "rotation_matrix": R.tolist(),
        "translation_vector": t.tolist(),
        "reprojection_error": reprojection_error,
    }
    with open(filepath, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
    print(f"Extrinsics saved to {filepath}")


def load_extrinsics(filepath):
    """Load extrinsic calibration from JSON."""
    with open(filepath, "r", encoding="utf-8") as f:
        data = json.load(f)
    R = np.array(data["rotation_matrix"])
    t = np.array(data["translation_vector"])
    error = data["reprojection_error"]
    print(f"Extrinsics loaded from {filepath}, reprojection_error={error:.4f}")
    return R, t, error


# ── Projection helpers ────────────────────────────────────────────

def project_lidar_to_image(K, R, t, lidar_points_3d):
    """
    Project LiDAR 3D points onto the image plane.
    lidar_points_3d: Nx3 array (x,y,z in LiDAR frame)
    Returns: Nx2 pixel coordinates, N depth values
    """
    # Transform to camera frame
    points_cam = (R @ lidar_points_3d.T).T + t.reshape(1, 3)

    # Only keep points in front of camera (z > 0)
    in_front = points_cam[:, 2] > 0
    points_cam = points_cam[in_front]

    # Project
    pixels = (K @ points_cam.T).T
    pixels = pixels[:, :2] / pixels[:, 2:3]

    return pixels, points_cam[:, 2], in_front


def draw_projected_points(image, pixels, depths, max_depth=30.0, radius=2):
    """Draw projected LiDAR/Radar points on image, colored by depth."""
    h, w = image.shape[:2]
    for i, (px, py) in enumerate(pixels):
        if 0 <= px < w and 0 <= py < h:
            d = depths[i]
            ratio = min(d / max_depth, 1.0)
            # Red (near) → Blue (far)
            color = (int(255 * ratio), 0, int(255 * (1 - ratio)))
            cv2.circle(image, (int(px), int(py)), radius, color, -1)
    return image


# ── Checkerboard helpers ──────────────────────────────────────────

def parse_pattern(text):
    """Parse "9x6" into (cols, rows) of inner corners; for use as an argparse type."""
    try:
        cols, rows = (int(part) for part in text.lower().split("x"))
    except ValueError:
        raise argparse.ArgumentTypeError(f"棋盘格规格应写成 列x行（如 9x6），收到 {text!r}") from None
    if cols < 2 or rows < 2:
        raise argparse.ArgumentTypeError("棋盘格内角点的列数和行数都必须 >= 2")
    return cols, rows

def find_corners(image, pattern_size, refine=True):
    """
    Find chessboard corners in an image.
    pattern_size: (cols, rows) of inner corners, e.g. (9,6)
    Returns: corners (Nx1x2) or None
    """
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCorners(gray, pattern_size, None)
    if found and refine:
        corners = cv2.cornerSubPix(
            gray, corners, (11, 11), (-1, -1),
            criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
        )
    return corners if found else None


def object_points(pattern_size, square_size):
    """
    Generate 3D object points for a chessboard pattern.
    pattern_size: (cols, rows) of inner corners
    square_size: physical size of each square (mm or m)
    """
    cols, rows = pattern_size
    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_size
    return objp


# ── Radar data helpers ────────────────────────────────────────────

def load_radar_targets_csv(filepath, time_window=None, reference_timestamp=None):
    """
    Load radar target detections from CSV and convert to 3D points.

    Radar CSV columns:
        timestamp, cluster_id, dist_long, dist_lat, radial_distance,
        angle, vrel_long, height, rcs, dyn_prop, target_class

    Coordinate mapping (radar frame):
        x = dist_long  (forward, meters)
        y = dist_lat   (left, meters)
        z = height     (up, meters)

    Args:
        filepath: Path to radar CSV log.
        time_window: If set, only return targets within ±time_window seconds
                     of reference_timestamp (default: None = all targets).
        reference_timestamp: Datetime string or datetime object for filtering.

    Returns:
        points: Nx3 numpy array of (x, y, z) in meters.
        timestamps: List of timestamp strings for each point.
        metadata: List of dicts with full row data for each point.
    """
    points = []
    timestamps = []
    metadata = []

    # Parse reference timestamp if provided
    ref_dt = None
    if reference_timestamp is not None and time_window is not None:
        if isinstance(reference_timestamp, str):
            ref_dt = datetime.strptime(reference_timestamp, "%Y-%m-%d %H:%M:%S.%f")
        else:
            ref_dt = reference_timestamp

    # utf-8-sig 兼容带 BOM 的文件；表头和值去掉空白，兼容带对齐空格的历史筛选 CSV
    with open(filepath, "r", encoding="utf-8-sig", newline="") as f:
        reader = csv.reader(line for line in f if line.strip() and not line.lstrip().startswith("#"))
        cols = [name.strip() for name in next(reader, [])]
        missing = [name for name in ("timestamp", "dist_long", "dist_lat", "height") if name not in cols]
        if missing:
            raise ValueError(f"Radar CSV {filepath} missing expected column(s): {', '.join(missing)}")

        for parts in reader:
            row = {name: value.strip() for name, value in zip(cols, parts)}
            ts_str = row.get("timestamp", "")

            # Time window filtering
            if ref_dt is not None:
                try:
                    pt_dt = datetime.strptime(ts_str, "%Y-%m-%d %H:%M:%S.%f")
                except ValueError:
                    continue
                if abs((pt_dt - ref_dt).total_seconds()) > time_window:
                    continue

            try:
                point = [float(row["dist_long"]), float(row["dist_lat"]), float(row["height"])]
            except (KeyError, ValueError):
                continue
            points.append(point)
            timestamps.append(ts_str)
            metadata.append(row)

    points_array = np.array(points, dtype=np.float32) if points else np.zeros((0, 3), dtype=np.float32)
    return points_array, timestamps, metadata


def load_radar_csv_as_pointcloud(filepath, time_window=0.5, reference_timestamp=None):
    """
    Convenience wrapper: load radar targets as a dense-style pointcloud array.
    Compatible with existing calibrate_joint.py interfaces.
    """
    pts, _, _ = load_radar_targets_csv(filepath, time_window, reference_timestamp)
    return pts
