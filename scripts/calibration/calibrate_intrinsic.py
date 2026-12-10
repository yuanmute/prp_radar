# 文件作用：从棋盘格图像计算相机内参矩阵 K 和畸变系数，保存内参 JSON，
# 并可展示原图与去畸变图的对照。默认读取 data/calibration/intrinsic_images/。
#
# 重要函数：
# - load_images(image_dir)：按文件名读取目录中支持的图片，跳过无法加载的文件。
# - detect_all_corners(images, pattern_size)：逐张检测棋盘格内角点，保留成功的
#   图像和对应的棋盘格三维坐标、图像二维角点。
# - calibrate(all_obj_points, all_img_points, image_size, square_size)：按实际格距
#   缩放棋盘格坐标，调用 OpenCV 标定并返回 K、畸变、误差及各视图姿态。
# - undistort_demo(images, K, dist, output_dir)：用一张有效图像生成原图/去畸变
#   对照，可保存对照图片并返回新的相机内参矩阵。
# - main()：解析图像目录和棋盘格规格，检查有效图片数量，计算并保存内参，
#   按需显示去畸变效果。
#
# 自带模板为 9×6 内角点、18 mm 方格（--square 默认 18，打印后请实测）。
# 误差为每点 RMS 重投影误差（像素），与 cv2.calibrateCamera 返回值同一口径。

"""
Camera intrinsic calibration using checkerboard images.

Usage:
    python calibrate_intrinsic.py [--images DIR] [--pattern 9x6] [--square 18] [--output intrinsics.json]

Steps:
    1. Load checkerboard images captured by capture_calibration.py
    2. Detect corners in each image
    3. Compute camera matrix K and distortion coefficients
    4. Evaluate reprojection error
    5. Save results to JSON
"""
import argparse
import glob
import os
from pathlib import Path

import cv2
import numpy as np

if __package__:
    from .utils import find_corners, object_points, parse_pattern, save_intrinsics
else:
    from utils import find_corners, object_points, parse_pattern, save_intrinsics

CALIBRATION_DIR = Path(__file__).resolve().parents[2] / "data" / "calibration"
MIN_IMAGES = 5


def load_images(image_dir):
    """Load all images from directory."""
    extensions = ["*.png", "*.jpg", "*.bmp", "*.tif"]
    files = []
    for ext in extensions:
        files.extend(glob.glob(os.path.join(image_dir, ext)))
    files.sort()
    print(f"Found {len(files)} images in {image_dir}")
    images = []
    for f in files:
        img = cv2.imread(f)
        if img is not None:
            images.append((f, img))
    return images


def detect_all_corners(images, pattern_size):
    """Detect checkerboard corners in all images. Return successful detections."""
    objp = object_points(pattern_size, 1.0)  # Unit coordinates, scale later

    all_obj_points = []
    all_img_points = []
    valid_images = []

    for filepath, img in images:
        corners = find_corners(img, pattern_size)
        if corners is not None:
            all_obj_points.append(objp)
            all_img_points.append(corners)
            valid_images.append((filepath, img))
            print(f"  [OK] {os.path.basename(filepath)}: {len(corners)} corners detected")
        else:
            print(f"  [SKIP] {os.path.basename(filepath)}: no corners found")

    print(f"\nValid images: {len(valid_images)}/{len(images)}")
    return all_obj_points, all_img_points, valid_images


def calibrate(all_obj_points, all_img_points, image_size, square_size):
    """
    Run intrinsic calibration.
    Returns K, dist, reprojection_error, rvecs, tvecs
    """
    # Scale object points by actual square size
    scaled_obj_points = [p * square_size for p in all_obj_points]

    print(f"\nRunning calibration with {len(all_obj_points)} images...")
    print(f"Image size: {image_size}, Square size: {square_size}")

    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(
        scaled_obj_points, all_img_points, image_size, None, None
    )

    # 每点 RMS 重投影误差（像素）：sqrt(所有角点误差平方和 / 角点总数)，
    # 与 calibrateCamera 返回值同一口径；同时打印每张图的 RMS，便于剔除坏图。
    total_sq = 0.0
    total_pts = 0
    for i in range(len(scaled_obj_points)):
        projected, _ = cv2.projectPoints(scaled_obj_points[i], rvecs[i], tvecs[i], K, dist)
        sq = cv2.norm(all_img_points[i], projected, cv2.NORM_L2SQR)
        total_sq += sq
        total_pts += len(projected)
        print(f"  view {i+1:02d}: RMS {np.sqrt(sq / len(projected)):.4f} px")

    mean_error = float(np.sqrt(total_sq / total_pts))
    print(f"\nReprojection RMS error: {mean_error:.4f} pixels (OpenCV: {rms:.4f})")

    # Print results
    print(f"\nCamera Matrix K:")
    print(K)
    print(f"\nDistortion Coefficients:")
    print(dist.ravel())
    print(f"  fx={K[0,0]:.2f}, fy={K[1,1]:.2f}")
    print(f"  cx={K[0,2]:.2f}, cy={K[1,2]:.2f}")

    return K, dist, mean_error, rvecs, tvecs


def undistort_demo(images, K, dist, output_dir=None):
    """Show undistortion results for a sample image."""
    if not images:
        return

    filepath, img = images[0]
    h, w = img.shape[:2]

    # Compute optimal new camera matrix
    new_K, roi = cv2.getOptimalNewCameraMatrix(K, dist, (w, h), 1, (w, h))

    undistorted = cv2.undistort(img, K, dist, None, new_K)

    # Side-by-side comparison
    comparison = np.hstack([img, undistorted])
    cv2.putText(comparison, "Original", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
    cv2.putText(comparison, "Undistorted", (w + 10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

    if output_dir:
        out_path = os.path.join(output_dir, "undistort_comparison.png")
        cv2.imwrite(out_path, comparison)
        print(f"Undistortion comparison saved to {out_path}")

    cv2.imshow("Undistortion Comparison", comparison)
    print("Press any key to close undistortion demo...")
    cv2.waitKey(0)
    cv2.destroyAllWindows()

    return new_K


def main():
    parser = argparse.ArgumentParser(description="Camera intrinsic calibration")
    parser.add_argument("--images", default=str(CALIBRATION_DIR / "intrinsic_images"),
                        help="Directory with checkerboard images")
    parser.add_argument("--pattern", type=parse_pattern, default=(9, 6),
                        help="Checkerboard inner corners (cols x rows)")
    parser.add_argument("--square", type=float, default=18.0,
                        help="Square size in mm (bundled template: 18 mm; measure the print)")
    parser.add_argument("--output", default=str(CALIBRATION_DIR / "intrinsics.json"),
                        help="Output JSON file for calibration results")
    parser.add_argument("--demo", action="store_true", help="Show undistortion demo")
    args = parser.parse_args()

    pattern_size = args.pattern

    # Load images
    images = load_images(args.images)
    if len(images) < MIN_IMAGES:
        print(f"Found {len(images)} readable images in {args.images}; need at least {MIN_IMAGES}. "
              "Capture more with capture_calibration.py")
        return 1

    # Detect corners
    all_obj_points, all_img_points, valid_images = detect_all_corners(images, pattern_size)
    if len(valid_images) < MIN_IMAGES:
        print(f"Only {len(valid_images)} images with detected corners. Need at least {MIN_IMAGES}.")
        return 1

    # Get image size from first valid image
    image_size = (valid_images[0][1].shape[1], valid_images[0][1].shape[0])
    mismatched = [f for f, img in valid_images if (img.shape[1], img.shape[0]) != image_size]
    if mismatched:
        print(f"All images must be {image_size[0]}x{image_size[1]}; mismatched: {mismatched}")
        return 1

    # Calibrate
    K, dist, error, rvecs, tvecs = calibrate(
        all_obj_points, all_img_points, image_size, args.square
    )

    # Save
    os.makedirs(os.path.dirname(args.output) or ".", exist_ok=True)
    save_intrinsics(args.output, K, dist, error, image_size)

    # Evaluate quality
    if error < 0.5:
        print(f"\n*** EXCELLENT calibration (error < 0.5 px) ***")
    elif error < 1.0:
        print(f"\n*** GOOD calibration (error < 1.0 px) ***")
    elif error < 2.0:
        print(f"\n*** ACCEPTABLE calibration (error < 2.0 px) ***")
    else:
        print(f"\n*** POOR calibration (error >= 2.0 px) — recapture with better coverage ***")

    # Demo
    if args.demo:
        undistort_demo(valid_images, K, dist, os.path.dirname(args.output))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
