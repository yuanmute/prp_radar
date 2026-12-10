# 文件作用：支持 6×6 Kalibr AprilGrid 标定板（带局部污染/遮挡容错、支持 X/Y 各向异性
# 实测尺寸）的相机内参采集与标定脚本，输出与外参标定兼容的 intrinsics.json。
#
# 重要函数：
# - aprilgrid_geometry(...)：根据列数、行数、板宽/高（mm）和间距比计算标签与间距尺寸。
# - refine_quad_by_edges(gray, quad, gx, gy)：回到原始灰度图对标签四条边做亚像素梯度
#   直线拟合与求交，消除分离角点小方块时膨胀造成的角点内缩误差。
# - detect_aprilgrid_corners(...)：多核分离后用 OpenCV DICT_APRILTAG_36h11 识别标签 ID，
#   自动跳过破损标签并生成对应的 3D/2D 角点对。
# - capture_aprilgrid(...)：连接 RTSP 相机实时预览识别结果，按空格保存标定图像。
# - calibrate_from_images(...)：读取采集图像，计算相机矩阵 K、畸变系数与每图 RMS 误差，
#   保存到 data/calibration/intrinsics.json。
# - main()：提供 --mode capture / calibrate 与 --verify-image 入口。

"""
Camera intrinsic capture and calibration for a 6x6 Kalibr AprilGrid target.

Usage:
    python scripts/calibration/calibrate_aprilgrid.py --mode capture --url <RTSP_URL> --count 20
    python scripts/calibration/calibrate_aprilgrid.py --mode calibrate --width 183.5 --height 165.0 --demo
    python scripts/calibration/calibrate_aprilgrid.py --verify-image path/to/scan.jpg
"""
import argparse
import glob
import os
import time
from pathlib import Path

import cv2
import numpy as np

if __package__:
    from .utils import RTSP_URL, connect_rtsp, get_video_info, save_intrinsics
else:
    from utils import RTSP_URL, connect_rtsp, get_video_info, save_intrinsics

CALIBRATION_DIR = Path(__file__).resolve().parents[2] / "data" / "calibration"
DEFAULT_IMAGES_DIR = CALIBRATION_DIR / "aprilgrid_images"
DEFAULT_INTRINSICS = CALIBRATION_DIR / "intrinsics.json"
MIN_IMAGES = 5


def aprilgrid_geometry(cols=6, rows=6, board_width=183.5, board_height=165.0, spacing_ratio=0.3):
    """Compute anisotropic tag size, border spacing, and pitch in mm."""
    units_x = cols + (cols + 1) * spacing_ratio
    units_y = rows + (rows + 1) * spacing_ratio
    tag_w = float(board_width) / units_x
    tag_h = float(board_height) / units_y
    sx = spacing_ratio * tag_w
    sy = spacing_ratio * tag_h
    return tag_w, tag_h, sx, sy, tag_w + sx, tag_h + sy


def tag_object_corners(tag_id, cols=6, rows=6, board_width=183.5, board_height=165.0, spacing_ratio=0.3):
    """Return 4x3 float32 3D coordinates (mm) for a Kalibr AprilGrid tag's OpenCV corners.

    Kalibr AprilGrid places tag 0 at bottom-left, increasing left-to-right then bottom-to-top,
    with each tag36h11 rotated 180 deg so OpenCV's (c0, c1, c2, c3) map to (BR, BL, TL, TR).
    """
    tag_w, tag_h, sx, sy, pitch_x, pitch_y = aprilgrid_geometry(
        cols, rows, board_width, board_height, spacing_ratio
    )
    col = tag_id % cols
    row = tag_id // cols
    x0 = sx + col * pitch_x
    y0 = sy + row * pitch_y
    return np.array([
        [x0 + tag_w, y0, 0.0],
        [x0, y0, 0.0],
        [x0, y0 + tag_h, 0.0],
        [x0 + tag_w, y0 + tag_h, 0.0],
    ], dtype=np.float32)


def _build_detector():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    params = cv2.aruco.DetectorParameters()
    params.errorCorrectionRate = 0.6
    params.perspectiveRemoveIgnoredMarginPerCell = 0.25
    params.polygonalApproxAccuracyRate = 0.05
    return cv2.aruco.ArucoDetector(dictionary, params)


def refine_quad_by_edges(gray, quad, gx=None, gy=None):
    """Fit each tag edge on the original grayscale image and intersect adjacent lines."""
    quad = np.asarray(quad, dtype=np.float64)
    center = quad.mean(axis=0)
    h, w = gray.shape
    if gx is None:
        gx = cv2.Sobel(gray, cv2.CV_64F, 1, 0, ksize=3)
    if gy is None:
        gy = cv2.Sobel(gray, cv2.CV_64F, 0, 1, ksize=3)

    edge_len_mean = np.mean([np.linalg.norm(quad[(i + 1) % 4] - quad[i]) for i in range(4)])
    max_out = max(6.0, 0.12 * edge_len_mean)
    ts = np.linspace(0.22, 0.78, 17)
    ss = np.linspace(-3.0, max_out, int(round((max_out + 3.0) * 4)) + 1)
    ds = ss[1] - ss[0]

    lines = []
    for i in range(4):
        p1, p2 = quad[i], quad[(i + 1) % 4]
        vec = p2 - p1
        elen = np.linalg.norm(vec)
        if elen < 8.0:
            return None
        u = vec / elen
        n = np.array([-u[1], u[0]])
        mid = 0.5 * (p1 + p2)
        if np.dot(n, mid - center) < 0:
            n = -n

        edge_pts = []
        for t in ts:
            base = p1 + t * vec
            vals = []
            coords = []
            for s in ss:
                x = base[0] + s * n[0]
                y = base[1] + s * n[1]
                if 1 <= x < w - 2 and 1 <= y < h - 2:
                    xi, yi = int(round(x)), int(round(y))
                    vals.append(gx[yi, xi] * n[0] + gy[yi, xi] * n[1])
                    coords.append(s)
            if not vals:
                continue
            idx = int(np.argmax(vals))
            if vals[idx] <= 20.0:
                continue
            s_peak = coords[idx]
            if 0 < idx < len(vals) - 1:
                y0, y1, y2 = vals[idx - 1], vals[idx], vals[idx + 1]
                denom = y0 - 2.0 * y1 + y2
                if abs(denom) > 1e-6:
                    s_peak += 0.5 * (y0 - y2) / denom * ds
            edge_pts.append(base + s_peak * n)

        if len(edge_pts) < 6:
            return None
        vx, vy, x0, y0 = cv2.fitLine(
            np.asarray(edge_pts, dtype=np.float32), cv2.DIST_HUBER, 0, 0.01, 0.01
        ).ravel()
        lines.append((np.array([x0, y0], dtype=np.float64), np.array([vx, vy], dtype=np.float64)))

    corners = []
    for i in range(4):
        pa, da = lines[(i - 1) % 4]
        pb, db = lines[i]
        det_val = da[0] * (-db[1]) - da[1] * (-db[0])
        if abs(det_val) < 1e-6:
            return None
        rhs = pb - pa
        t = (rhs[0] * (-db[1]) - rhs[1] * (-db[0])) / det_val
        corners.append(pa + t * da)
    return np.asarray(corners, dtype=np.float32)


def detect_aprilgrid_corners(
    image,
    cols=6,
    rows=6,
    board_width=183.5,
    board_height=165.0,
    spacing_ratio=0.3,
    min_tags=8,
    refine=True,
):
    """Detect AprilGrid tags, refine corners on original grayscale, and return 3D-2D pairs."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    detector = _build_detector()

    raw_found = {}
    kernels = [(cv2.MORPH_RECT, 3), (cv2.MORPH_ELLIPSE, 5), (cv2.MORPH_CROSS, 3)]
    max_id = cols * rows
    for k_shape, k_size in kernels:
        sep = cv2.dilate(gray, cv2.getStructuringElement(k_shape, (k_size, k_size)))
        corners_list, ids, _ = detector.detectMarkers(sep)
        if ids is None:
            continue
        for mid, cc in zip(ids.flatten().tolist(), corners_list):
            if 0 <= mid < max_id and mid not in raw_found:
                raw_found[mid] = cc[0].astype(np.float32)

    if len(raw_found) < min_tags:
        return None

    gx = cv2.Sobel(gray, cv2.CV_64F, 1, 0, ksize=3) if refine else None
    gy = cv2.Sobel(gray, cv2.CV_64F, 0, 1, ksize=3) if refine else None

    obj_parts = []
    img_parts = []
    quads_by_id = {}
    for mid in sorted(raw_found):
        quad = refine_quad_by_edges(gray, raw_found[mid], gx, gy) if refine else raw_found[mid]
        if quad is None:
            continue
        quads_by_id[mid] = quad
        obj_parts.append(
            tag_object_corners(mid, cols, rows, board_width, board_height, spacing_ratio)
        )
        img_parts.append(quad)

    if len(quads_by_id) < min_tags:
        return None

    obj_points = np.vstack(obj_parts).astype(np.float32)
    img_points = np.vstack(img_parts).reshape(-1, 1, 2).astype(np.float32)
    return obj_points, img_points, sorted(quads_by_id.keys()), quads_by_id


def draw_aprilgrid(display, quads_by_id):
    """Draw detected AprilGrid quads and IDs onto an image."""
    for mid, quad in quads_by_id.items():
        pts = np.round(quad).astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(display, [pts], True, (0, 255, 0), 2)
        cx, cy = np.round(quad.mean(axis=0)).astype(int)
        cv2.putText(display, str(mid), (cx - 10, cy + 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 2)


def capture_aprilgrid(
    cap,
    output_dir,
    target_count=20,
    cols=6,
    rows=6,
    board_width=183.5,
    board_height=165.0,
    spacing_ratio=0.3,
    min_tags=8,
):
    """Capture AprilGrid images from live RTSP stream."""
    os.makedirs(output_dir, exist_ok=True)
    saved = 0
    frame_idx = 0
    last_save_time = 0.0
    total_tags = cols * rows

    print("\n=== AprilGrid Intrinsic Calibration Capture ===")
    print(f"Target: {target_count} images ({cols}x{rows}, {board_width}x{board_height} mm)")
    print("Move the board across center/corners and tilt angles. Press SPACE to save, 'q' to quit.\n")

    while saved < target_count:
        ret, frame = cap.read()
        if not ret:
            print("Cannot read frame")
            break
        frame_idx += 1
        display = frame.copy()

        det = detect_aprilgrid_corners(
            frame, cols, rows, board_width, board_height, spacing_ratio, min_tags=min_tags, refine=False
        )
        if det is not None:
            _, _, det_ids, quads = det
            draw_aprilgrid(display, quads)
            status = f"DETECTED {len(det_ids)}/{total_tags} tags - Press SPACE ({saved}/{target_count})"
            color = (0, 255, 0)
        else:
            status = f"Need >= {min_tags} tags ({saved}/{target_count})"
            color = (0, 0, 255)

        cv2.putText(display, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.75, color, 2)
        cv2.putText(display, f"Frame: {frame_idx}", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        cv2.imshow("AprilGrid Calibration Capture", display)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            print("User quit")
            break
        if key == ord(" ") and det is not None:
            now = time.time()
            if now - last_save_time < 1.0:
                continue
            last_save_time = now
            filename = os.path.join(output_dir, f"calib_{saved + 1:03d}.png")
            cv2.imwrite(filename, frame)
            saved += 1
            print(f"Saved {filename} ({saved}/{target_count}, {len(det[2])} tags)")

    print(f"\nCapture complete: {saved} images saved to {output_dir}")
    return saved


def load_images(image_dir):
    """Load supported images sorted by filename."""
    files = []
    for ext in ("*.png", "*.jpg", "*.jpeg", "*.bmp", "*.tif"):
        files.extend(glob.glob(os.path.join(image_dir, ext)))
    files.sort()
    images = []
    for f in files:
        img = cv2.imread(f)
        if img is not None:
            images.append((f, img))
    print(f"Found {len(images)} readable images in {image_dir}")
    return images


def calibrate_from_images(
    image_dir,
    output_path,
    cols=6,
    rows=6,
    board_width=183.5,
    board_height=165.0,
    spacing_ratio=0.3,
    min_tags=8,
    demo=False,
):
    """Run AprilGrid intrinsic calibration and save intrinsics JSON."""
    images = load_images(image_dir)
    if len(images) < MIN_IMAGES:
        print(f"Need at least {MIN_IMAGES} images, found {len(images)}.")
        return 1

    all_obj, all_img, valid_images = [], [], []
    for filepath, img in images:
        det = detect_aprilgrid_corners(
            img, cols, rows, board_width, board_height, spacing_ratio, min_tags=min_tags, refine=True
        )
        if det is not None:
            obj_pts, img_pts, det_ids, _ = det
            all_obj.append(obj_pts)
            all_img.append(img_pts)
            valid_images.append((filepath, img))
            print(f"  [OK] {os.path.basename(filepath)}: {len(det_ids)}/{cols * rows} tags ({len(img_pts)} corners)")
        else:
            print(f"  [SKIP] {os.path.basename(filepath)}: < {min_tags} tags detected")

    if len(valid_images) < MIN_IMAGES:
        print(f"Only {len(valid_images)} valid images; need at least {MIN_IMAGES}.")
        return 1

    image_size = (valid_images[0][1].shape[1], valid_images[0][1].shape[0])
    mismatched = [f for f, im in valid_images if (im.shape[1], im.shape[0]) != image_size]
    if mismatched:
        print(f"Image size mismatch (expected {image_size}): {mismatched}")
        return 1

    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(all_obj, all_img, image_size, None, None)

    total_sq = 0.0
    total_pts = 0
    for i in range(len(all_obj)):
        proj, _ = cv2.projectPoints(all_obj[i], rvecs[i], tvecs[i], K, dist)
        sq = cv2.norm(all_img[i], proj, cv2.NORM_L2SQR)
        total_sq += sq
        total_pts += len(proj)
        print(f"  view {i + 1:02d} ({os.path.basename(valid_images[i][0])}): RMS {np.sqrt(sq / len(proj)):.4f} px")

    mean_error = float(np.sqrt(total_sq / total_pts))
    print(f"\nReprojection RMS error: {mean_error:.4f} pixels (OpenCV: {rms:.4f})")
    print(f"Camera Matrix K:\n{K}")
    print(f"Distortion Coefficients: {dist.ravel()}")

    os.makedirs(os.path.dirname(output_path) or ".", exist_ok=True)
    save_intrinsics(output_path, K, dist, mean_error, image_size)

    if demo and valid_images:
        _, sample = valid_images[0]
        h, w = sample.shape[:2]
        new_K, _ = cv2.getOptimalNewCameraMatrix(K, dist, (w, h), 1, (w, h))
        undistorted = cv2.undistort(sample, K, dist, None, new_K)
        comp = np.hstack([sample, undistorted])
        cv2.putText(comp, "Original", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        cv2.putText(comp, "Undistorted", (w + 10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        out_img = os.path.join(os.path.dirname(output_path) or ".", "undistort_comparison.png")
        cv2.imwrite(out_img, comp)
        print(f"Undistortion comparison saved to {out_img}")
        cv2.imshow("Undistortion Comparison", comp)
        cv2.waitKey(0)
        cv2.destroyAllWindows()
    return 0


def verify_single_image(image_path, cols=6, rows=6, board_width=183.5, board_height=165.0, spacing_ratio=0.3):
    """Detect AprilGrid on a single image and report homography fit RMS."""
    img = cv2.imread(image_path)
    if img is None:
        print(f"Cannot read image: {image_path}")
        return 1
    det = detect_aprilgrid_corners(
        img, cols, rows, board_width, board_height, spacing_ratio, min_tags=4, refine=True
    )
    if det is None:
        print("Detection failed (< 4 tags).")
        return 1
    obj_pts, img_pts, det_ids, _ = det
    obj_2d = obj_pts[:, :2]
    im_2d = img_pts.reshape(-1, 2)
    H, _ = cv2.findHomography(obj_2d, im_2d, 0)
    proj = cv2.perspectiveTransform(obj_2d.reshape(-1, 1, 2), H).reshape(-1, 2)
    err = np.linalg.norm(proj - im_2d, axis=1)
    rms = float(np.sqrt(np.mean(err ** 2)))
    print(f"Detected {len(det_ids)}/{cols * rows} tags ({len(im_2d)} corners), missing={sorted(set(range(cols * rows)) - set(det_ids))}")
    print(f"Planar homography RMS: {rms:.4f} px, max: {err.max():.4f} px")
    return 0


def main():
    parser = argparse.ArgumentParser(description="6x6 Kalibr AprilGrid intrinsic calibration")
    parser.add_argument("--mode", choices=["capture", "calibrate"], default="calibrate",
                        help="capture images from RTSP or calibrate from saved images")
    parser.add_argument("--url", default=RTSP_URL, help="RTSP camera URL (or set RTSP_URL)")
    parser.add_argument("--images", default=str(DEFAULT_IMAGES_DIR), help="Directory for calibration images")
    parser.add_argument("--output", default=str(DEFAULT_INTRINSICS), help="Output intrinsics JSON path")
    parser.add_argument("--count", type=int, default=20, help="Target number of images to capture")
    parser.add_argument("--cols", type=int, default=6, help="AprilGrid tag columns")
    parser.add_argument("--rows", type=int, default=6, help="AprilGrid tag rows")
    parser.add_argument("--width", type=float, default=183.5, help="Measured full pattern width in mm")
    parser.add_argument("--height", type=float, default=165.0, help="Measured full pattern height in mm")
    parser.add_argument("--spacing-ratio", type=float, default=0.3, help="Kalibr tagSpacing ratio")
    parser.add_argument("--min-tags", type=int, default=8, help="Minimum tags required per image")
    parser.add_argument("--demo", action="store_true", help="Show and save undistortion comparison")
    parser.add_argument("--verify-image", default="", help="Run detection & homography check on one image")
    args = parser.parse_args()

    if args.verify_image:
        return verify_single_image(
            args.verify_image, args.cols, args.rows, args.width, args.height, args.spacing_ratio
        )

    if args.mode == "capture":
        cap = connect_rtsp(args.url)
        try:
            get_video_info(cap)
            capture_aprilgrid(
                cap, args.images, args.count,
                args.cols, args.rows, args.width, args.height, args.spacing_ratio, args.min_tags
            )
        finally:
            cap.release()
            cv2.destroyAllWindows()
        return 0

    return calibrate_from_images(
        args.images, args.output,
        args.cols, args.rows, args.width, args.height, args.spacing_ratio, args.min_tags, args.demo
    )


if __name__ == "__main__":
    raise SystemExit(main())
