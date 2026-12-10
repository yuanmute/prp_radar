# 文件作用：建立传感器三维点与相机像素的对应关系，求解传感器到相机的
# 旋转 R、平移 t，保存外参并展示投影。毫米波雷达使用 --radar 的手动对应模式。
#
# 重要函数：
# - manual_point_matching(...)：加载图像和传感器数据，在去畸变图像中交互
#   选点，由用户输入每个像素对应的三维坐标，返回 3D/2D 对应点数组。
# - manual_point_matching.on_click(...)：鼠标回调，记录并标注用户点击的像素。
# - board_based_calibration(...)：检测图像棋盘格，在稠密 LiDAR 点云中寻找
#   平面并构造角点对应；这条路线不适用于毫米波雷达的稀疏目标。
# - detect_plane_ransac(...)：反复抽取三个点建立平面，返回内点最多的平面模型
#   及点掩码，供标定板点云筛选使用。
# - extract_board_corners_from_plane(...)：用 PCA 建立平面局部方向，并按点云
#   范围构造三维角点网格；当前是几何近似，没有直接检测真实棋盘角点。
# - solve_extrinsics(K, dist, lidar_points_3d, image_points_2d)：用 solvePnP 求
#   旋转和平移；点数足够时以初值再次求解，并统计像素重投影误差。
# - visualize_projection(...)：把雷达或 LiDAR 点投影到去畸变图像，显示并保存
#   叠加图，供人工检查标定结果。
# - load_pointcloud_csv(filepath)：读取 CSV 前三列 xyz，跳过注释和非数值行。
# - load_pointcloud_pcd(filepath)：读取简单 ASCII PCD 的前三列 xyz。
# - save_correspondences(...) / load_correspondences(filepath)：保存或读取对应点
#   （x,y,z,u,v）。手动选点后自动存为 <输出名>_points.csv，可用 --points 重新求解。
# - main()：读取内参和文件路径，选择首组图像/点云，调用对应方法，保存外参
#   到 data/calibration/extrinsics.json，并按需检查投影。
#
# 选点在去畸变图像上进行，求解与可视化统一使用去畸变相机矩阵 new_K、零畸变。
# 4~5 个对应点用 EPnP 取初值（ITERATIVE 对不共面点至少要 6 个），再统一 LM 精化。
# 目前只使用首组图像/点云，多组数据联合求解的限制见 docs/CALIBRATION_GUIDE.md。

"""
Camera-LiDAR joint (extrinsic) calibration.

Two methods supported:
    1. point_matching: Use manually matched 3D-2D point pairs → solvePnP
    2. board_based: Use calibration board corners detected in both image and pointcloud

Usage:
    python calibrate_joint.py --intrinsics intrinsics.json --method point_matching [--output extrinsics.json]

Steps:
    1. Load camera intrinsics (K, dist) from intrinsic calibration result
    2. Load paired image + pointcloud data
    3. Establish 3D-2D correspondences (LiDAR 3D points ↔ image 2D pixels)
    4. Solve for rotation R and translation t using solvePnP + refinement
    5. Evaluate reprojection error
    6. Save extrinsic results to JSON
    7. Visualize projected LiDAR points on image for verification
"""
import argparse
import glob
import os
from pathlib import Path

import cv2
import numpy as np

if __package__:
    from .utils import (
        load_intrinsics, save_extrinsics, parse_pattern,
        project_lidar_to_image, draw_projected_points,
        find_corners, load_radar_csv_as_pointcloud,
    )
else:
    from utils import (
        load_intrinsics, save_extrinsics, parse_pattern,
        project_lidar_to_image, draw_projected_points,
        find_corners, load_radar_csv_as_pointcloud,
    )

CALIBRATION_DIR = Path(__file__).resolve().parents[2] / "data" / "calibration"


# ── Method 1: Manual point matching ────────────────────────────────

def manual_point_matching(image_path, pointcloud_path, K, dist, sensor_type="lidar"):
    """
    Interactive 3D-2D point matching for joint calibration.
    User clicks corresponding points in image and identifies them in pointcloud.

    For mmWave radar (sensor_type="radar"):
        - Radar CSV format: dist_long (x, forward), dist_lat (y, left), height (z, up)
        - Enter coordinates as: dist_long,dist_lat,height  (all in meters)
        - Example: 5.2,-0.3,0.5  means 5.2m ahead, 0.3m right, 0.5m high
    """
    img = cv2.imread(image_path)
    if img is None:
        raise FileNotFoundError(f"Cannot load image: {image_path}")

    # Load pointcloud or radar targets
    if sensor_type == "radar":
        pc_points = load_radar_csv_as_pointcloud(pointcloud_path)
        print(f"Loaded {len(pc_points)} radar targets from {pointcloud_path}")
    else:
        pc_points = load_pointcloud_csv(pointcloud_path)

    sensor_label = "Radar" if sensor_type == "radar" else "LiDAR"
    print(f"\n=== Manual Point Matching ({sensor_label}) ===")
    print(f"Image: {image_path}")
    print(f"Pointcloud: {len(pc_points)} points from {pointcloud_path}")
    print("Click on feature points in the image. Press 'd' when done, 'r' to reset.")
    if sensor_type == "radar":
        print("RADAR COORDINATE FORMAT: dist_long,dist_lat,height  (in meters)")
        print("  dist_long = forward distance, dist_lat = lateral (positive=left), height = elevation")
        print("  Example corner reflector at 5m ahead, 0.3m right, 0.5m high -> enter: 5.0,-0.3,0.5")
    print()

    # Undistort image for better visualization
    h, w = img.shape[:2]
    new_K, roi = cv2.getOptimalNewCameraMatrix(K, dist, (w, h), 1, (w, h))
    img_undist = cv2.undistort(img, K, dist, None, new_K)

    image_points = []

    def on_click(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            image_points.append([x, y])
            cv2.circle(img_undist, (x, y), 5, (0, 255, 0), -1)
            cv2.putText(img_undist, f"{len(image_points)}", (x+10, y-10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            cv2.imshow("Select Points", img_undist)

    cv2.imshow("Select Points", img_undist)
    cv2.setMouseCallback("Select Points", on_click)

    print("Select at least 4 corresponding points in the image (6 or more recommended).")
    print("Then map each image point to its 3D coordinate in the LiDAR frame.")
    print("Press 'd' when done selecting, 'q' to quit.\n")

    while True:
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            cv2.destroyAllWindows()
            return None, None
        elif key == ord('d'):
            break
        elif key == ord('r'):
            image_points.clear()
            img_undist = cv2.undistort(cv2.imread(image_path), K, dist, None, new_K)
            cv2.imshow("Select Points", img_undist)

    cv2.destroyAllWindows()

    if len(image_points) < 4:
        print("Need at least 4 points for solvePnP!")
        return None, None

    # Now user must provide 3D sensor coordinates for each selected image point
    coord_label = "Radar (dist_long,dist_lat,height)" if sensor_type == "radar" else "LiDAR (x,y,z)"
    print(f"\nYou selected {len(image_points)} image points:")
    lidar_3d_points = []

    for i, (px, py) in enumerate(image_points):
        print(f"  Point {i+1}: pixel ({px}, {py})")
        coord_str = input(f"  Enter {coord_label} for point {i+1}: ")
        try:
            coords = [float(v) for v in coord_str.strip().split(",")]
            if len(coords) != 3:
                print("  Invalid format, need x,y,z")
                return None, None
            lidar_3d_points.append(coords)
        except ValueError:
            print("  Invalid number format")
            return None, None

    return np.array(lidar_3d_points, dtype=np.float32), np.array(image_points, dtype=np.float32)


# ── Method 2: Calibration board based ──────────────────────────────

def board_based_calibration(image_path, pointcloud_path, K, dist, pattern_size, square_size):
    """
    Use a calibration board visible in both camera and LiDAR.
    Camera detects checkerboard corners; LiDAR detects board plane & corners.

    NOTE: This method requires a DENSE LiDAR pointcloud for RANSAC plane fitting.
    It is NOT suitable for mmWave radar (sparse targets). For radar, use --method point_matching.
    """
    img = cv2.imread(image_path)
    if img is None:
        raise FileNotFoundError(f"Cannot load image: {image_path}")

    # Undistort
    h, w = img.shape[:2]
    new_K, roi = cv2.getOptimalNewCameraMatrix(K, dist, (w, h), 1, (w, h))
    img_undist = cv2.undistort(img, K, dist, None, new_K)

    # Detect checkerboard corners in undistorted image
    corners = find_corners(img_undist, pattern_size)
    if corners is None:
        print("Checkerboard not detected in image!")
        return None, None

    # Load LiDAR pointcloud
    pc_points = load_pointcloud_csv(pointcloud_path)

    # ── LiDAR side: detect board plane ──
    print(f"\nDetecting calibration board in LiDAR pointcloud ({len(pc_points)} points)...")

    # RANSAC plane detection
    plane_mask, plane_model = detect_plane_ransac(pc_points)

    if plane_mask is None:
        print("No plane detected in pointcloud!")
        return None, None

    plane_points = pc_points[plane_mask]
    print(f"  Plane detected: {len(plane_points)} points, model={plane_model}")

    # Extract board corners from plane points
    board_corners_3d = extract_board_corners_from_plane(plane_points, pattern_size, square_size)

    if board_corners_3d is None:
        print("Could not extract board corners from LiDAR plane!")
        return None, None

    # ── Correspondences ──
    # image corners (undistorted) ↔ LiDAR 3D corners
    image_pts = corners.reshape(-1, 2).astype(np.float32)
    lidar_pts = board_corners_3d.astype(np.float32)

    print(f"\nEstablished {len(image_pts)} 3D-2D correspondences")

    return lidar_pts, image_pts


def detect_plane_ransac(points, distance_threshold=0.01, max_iterations=1000):
    """Detect dominant plane in pointcloud using RANSAC."""
    if len(points) < 3:
        return None, None

    best_mask = None
    best_inliers = 0
    best_model = None

    rng = np.random.default_rng(42)

    for _ in range(max_iterations):
        # Sample 3 random points
        idx = rng.choice(len(points), 3, replace=False)
        p1, p2, p3 = points[idx]

        # Compute plane normal
        v1 = p2 - p1
        v2 = p3 - p1
        normal = np.cross(v1, v2)
        norm_len = np.linalg.norm(normal)
        if norm_len < 1e-10:
            continue
        normal = normal / norm_len

        # Plane equation: normal · (point - p1) = 0  →  normal · point = d
        d = np.dot(normal, p1)

        # Compute distances
        distances = np.abs(np.dot(points, normal) - d)
        mask = distances < distance_threshold
        inliers = mask.sum()

        if inliers > best_inliers:
            best_inliers = inliers
            best_mask = mask
            best_model = (normal, d)

    return best_mask, best_model


def extract_board_corners_from_plane(plane_points, pattern_size, square_size):
    """
    Extract checkerboard corner 3D positions from the detected plane.
    Projects plane points to 2D (plane-local coords), then reconstructs corner grid.
    """
    cols, rows = pattern_size

    if len(plane_points) < cols * rows:
        return None

    # Fit plane using PCA
    center = plane_points.mean(axis=0)
    centered = plane_points - center
    cov = np.cov(centered.T)
    eigenvalues, eigenvectors = np.linalg.eigh(cov)

    # Sort by eigenvalue (descending) — first two are in-plane directions
    idx_sort = np.argsort(eigenvalues)[::-1]
    eigenvectors = eigenvectors[:, idx_sort]

    # In-plane basis vectors
    u = eigenvectors[:, 0]  # First principal direction
    v = eigenvectors[:, 1]  # Second principal direction

    # Project to 2D plane coordinates
    proj_u = centered @ u
    proj_v = centered @ v

    # Find extent and grid
    min_u, max_u = proj_u.min(), proj_u.max()
    min_v, max_v = proj_v.min(), proj_v.max()

    # Generate corner grid in plane-local coordinates
    corner_u = np.linspace(min_u, max_u, cols)
    corner_v = np.linspace(min_v, max_v, rows)

    # Create corner points in 3D
    corners_3d = []
    for vi in range(rows):
        for ui in range(cols):
            local = corner_u[ui] * u + corner_v[vi] * v + center
            corners_3d.append(local)

    return np.array(corners_3d)


# ── Solve extrinsics ────────────────────────────────────────────────

def solve_extrinsics(K, dist, lidar_points_3d, image_points_2d):
    """
    Solve camera-LiDAR extrinsic parameters (R, t) from 3D-2D correspondences.
    Uses solvePnP for initial estimate, then refines with Levenberg-Marquardt.

    4 个点只够得到一个解，无法发现选错的点；正式标定应使用 6 个以上、
    分布在不同距离/方位/高度的对应点。
    """
    lidar_points_3d = np.asarray(lidar_points_3d, dtype=np.float64).reshape(-1, 3)
    image_points_2d = np.asarray(image_points_2d, dtype=np.float64).reshape(-1, 2)
    count = len(lidar_points_3d)
    if count != len(image_points_2d):
        raise ValueError(f"3D 点数 ({count}) 与 2D 点数 ({len(image_points_2d)}) 不一致")
    if count < 4:
        raise ValueError("至少需要 4 组对应点")
    print(f"\nSolving extrinsics from {count} correspondences...")

    # SOLVEPNP_ITERATIVE 对不共面的点用 DLT 取初值，少于 6 个点会直接报错，
    # 因此 4~5 个点改用 EPnP 取初值，再统一用 LM 精化。
    flags = cv2.SOLVEPNP_ITERATIVE if count >= 6 else cv2.SOLVEPNP_EPNP
    success, rvec, tvec = cv2.solvePnP(lidar_points_3d, image_points_2d, K, dist, flags=flags)
    if not success:
        raise RuntimeError("solvePnP failed!")
    rvec, tvec = cv2.solvePnPRefineLM(lidar_points_3d, image_points_2d, K, dist, rvec, tvec)

    R = cv2.Rodrigues(rvec)[0]
    t = tvec.reshape(3, 1)

    # Compute reprojection error
    projected, _ = cv2.projectPoints(lidar_points_3d, rvec, tvec, K, dist)
    projected = projected.reshape(-1, 2)

    errors = np.linalg.norm(image_points_2d - projected, axis=1)
    mean_error = float(errors.mean())
    max_error = float(errors.max())
    if (R @ lidar_points_3d.T + t).T[:, 2].min() <= 0:
        print("  WARNING: some points end up behind the camera — check the point order and coordinates.")

    print(f"\nExtrinsic calibration results:")
    print(f"  Rotation R:\n{R}")
    print(f"  Translation t:\n{t.ravel()}")
    print(f"  Mean reprojection error: {mean_error:.4f} pixels")
    print(f"  Max reprojection error: {max_error:.4f} pixels")

    return R, t, mean_error


# ── Visualization ───────────────────────────────────────────────────

def visualize_projection(image_path, pointcloud_path, K, dist, R, t, is_radar=False):
    """Project sensor points onto undistorted image for visual verification."""
    img = cv2.imread(image_path)
    if img is None:
        raise FileNotFoundError(f"Cannot load image: {image_path}")

    if is_radar:
        pc_points = load_radar_csv_as_pointcloud(pointcloud_path)
        point_radius = 5  # Larger radius for sparse radar targets
        sensor_name = "Radar"
    else:
        pc_points = load_pointcloud_csv(pointcloud_path)
        point_radius = 2
        sensor_name = "LiDAR"

    h, w = img.shape[:2]
    new_K, roi = cv2.getOptimalNewCameraMatrix(K, dist, (w, h), 1, (w, h))
    img_undist = cv2.undistort(img, K, dist, None, new_K)

    # Project points using new_K (undistorted)
    pixels, depths, in_front = project_lidar_to_image(new_K, R, t, pc_points)

    # Draw projected points (use larger radius for sparse radar)
    result = draw_projected_points(img_undist.copy(), pixels, depths, radius=point_radius)

    # 先保存再显示：结果另存为 <原名>_projected<扩展名>，任何扩展名都不会覆盖原图
    source = Path(image_path)
    out_path = str(source.with_name(f"{source.stem}_projected{source.suffix}"))
    cv2.imwrite(out_path, result)
    print(f"Projection result saved to {out_path} ({len(pixels)} points in front of camera)")

    cv2.imshow(f"{sensor_name}-Camera Projection Verification", result)
    print("Press any key to close verification window...")
    cv2.waitKey(0)
    cv2.destroyAllWindows()


# ── Pointcloud I/O ──────────────────────────────────────────────────

def load_pointcloud_csv(filepath):
    """Load pointcloud from CSV file (x,y,z per line, skip # comments and headers)."""
    points = []
    with open(filepath, "r") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            # Skip header lines (non-numeric first column)
            try:
                float(line.split(",")[0])
            except ValueError:
                continue
            try:
                coords = [float(v) for v in line.split(",")]
                if len(coords) >= 3:
                    points.append(coords[:3])
            except ValueError:
                continue
    return np.array(points, dtype=np.float32) if points else np.zeros((0, 3), dtype=np.float32)


def load_pointcloud_pcd(filepath):
    """Load pointcloud from PCD file (simple ASCII format)."""
    points = []
    with open(filepath, "r") as f:
        header_done = False
        for line in f:
            if not header_done:
                if line.startswith("DATA") and "ascii" in line.lower():
                    header_done = True
                continue
            try:
                vals = [float(v) for v in line.strip().split()]
                if len(vals) >= 3:
                    points.append(vals[:3])
            except ValueError:
                continue
    return np.array(points, dtype=np.float32) if points else np.zeros((0, 3), dtype=np.float32)


# ── Main ────────────────────────────────────────────────────────────

def save_correspondences(filepath, points_3d, pixels_2d):
    """保存对应点（传感器坐标 x,y,z 与去畸变图像像素 u,v），便于复查或用 --points 重新求解。"""
    rows = np.hstack([np.asarray(points_3d).reshape(-1, 3), np.asarray(pixels_2d).reshape(-1, 2)])
    np.savetxt(filepath, rows, delimiter=",", header="x,y,z,u,v", comments="", fmt="%.6f")
    print(f"Correspondences saved to {filepath}")


def load_correspondences(filepath):
    """读取 save_correspondences() 保存的对应点，返回 (Nx3 三维点, Nx2 像素)。"""
    rows = np.loadtxt(filepath, delimiter=",", skiprows=1, ndmin=2)
    if rows.shape[1] != 5:
        raise ValueError(f"{filepath} 应有 5 列：x,y,z,u,v")
    return rows[:, :3].astype(np.float32), rows[:, 3:].astype(np.float32)


def main():
    parser = argparse.ArgumentParser(description="Camera-LiDAR/Radar joint calibration")
    parser.add_argument("--intrinsics", default=str(CALIBRATION_DIR / "intrinsics.json"),
                        help="Camera intrinsics JSON file")
    parser.add_argument("--method", choices=["point_matching", "board_based"],
                        default="point_matching",
                        help="Calibration method: point_matching (manual) or board_based")
    parser.add_argument("--image", default=str(CALIBRATION_DIR / "joint_data" / "images" / "joint_001_*.png"),
                        help="Calibration image path (glob allowed; the first match is used)")
    parser.add_argument("--pointcloud", default=str(CALIBRATION_DIR / "joint_data" / "pointclouds" / "joint_001_*.csv"),
                        help="LiDAR pointcloud / radar CSV path (glob allowed; the first match is used)")
    parser.add_argument("--points", default=None,
                        help="Reuse saved correspondences (CSV: x,y,z,u,v on the undistorted image) "
                             "instead of clicking; the pointcloud is then only needed for --verify")
    parser.add_argument("--pattern", type=parse_pattern, default=(9, 6),
                        help="Checkerboard inner corners, cols x rows (for board_based)")
    parser.add_argument("--square", type=float, default=18.0,
                        help="Square size in the unit of the pointcloud (for board_based)")
    parser.add_argument("--output", default=str(CALIBRATION_DIR / "extrinsics.json"),
                        help="Output JSON file for extrinsic results")
    parser.add_argument("--verify", action="store_true", help="Show projection verification")
    parser.add_argument("--radar", action="store_true",
                        help="Use mmWave radar mode (sparse targets, CSV with dist_long/dist_lat/height)")
    args = parser.parse_args()

    # Load intrinsics
    K, dist, _, _ = load_intrinsics(args.intrinsics)

    # Resolve actual file paths (handle glob patterns)
    image_files = sorted(glob.glob(args.image))
    pc_files = sorted(glob.glob(args.pointcloud))

    if not image_files:
        print(f"No images found at {args.image}")
        return 1
    need_pointcloud = args.points is None or args.verify
    if need_pointcloud and not pc_files:
        print(f"No pointclouds found at {args.pointcloud}")
        return 1

    # Use first pair for calibration
    image_path = image_files[0]
    pointcloud_path = pc_files[0] if pc_files else None
    sensor_str = "Radar" if args.radar else "LiDAR"
    print(f"Using ({sensor_str}): {image_path} + {pointcloud_path}")

    image = cv2.imread(image_path)
    if image is None:
        print(f"Cannot load image: {image_path}")
        return 1

    if args.radar and args.method == "board_based":
        print("WARNING: board_based method is unsuitable for mmWave radar!")
        print("  Radar outputs sparse targets, not dense pointclouds. Use --method point_matching instead.")
        print("  Falling back to point_matching...")
        args.method = "point_matching"

    sensor_type = "radar" if args.radar else "lidar"

    # Get 3D-2D correspondences
    if args.points:
        lidar_pts, image_pts = load_correspondences(args.points)
        print(f"Loaded {len(lidar_pts)} correspondences from {args.points}")
    elif args.method == "point_matching":
        lidar_pts, image_pts = manual_point_matching(image_path, pointcloud_path, K, dist, sensor_type)
    else:
        lidar_pts, image_pts = board_based_calibration(
            image_path, pointcloud_path, K, dist, args.pattern, args.square
        )

    if lidar_pts is None or image_pts is None:
        print("Failed to establish correspondences!")
        return 1

    os.makedirs(os.path.dirname(args.output) or ".", exist_ok=True)
    if not args.points:
        save_correspondences(str(Path(args.output).with_name(Path(args.output).stem + "_points.csv")),
                             lidar_pts, image_pts)

    # Solve extrinsics。像素是在去畸变图像上取的，必须用去畸变相机矩阵 new_K
    # 和零畸变求解，否则像素与模型不一致，外参会偏。R、t 仍是同一相机坐标系。
    img_h, img_w = image.shape[:2]
    new_K, _ = cv2.getOptimalNewCameraMatrix(K, dist, (img_w, img_h), 1, (img_w, img_h))
    R, t, error = solve_extrinsics(new_K, np.zeros(5), lidar_pts, image_pts)

    # Save
    save_extrinsics(args.output, R, t, error)

    # Verify
    if args.verify:
        visualize_projection(image_path, pointcloud_path, K, dist, R, t, is_radar=args.radar)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
