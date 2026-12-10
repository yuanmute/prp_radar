# 文件作用：从 RTSP 相机保存标定图像。内参模式采集不同姿态的棋盘格；
# 联合模式保存图像、时间日志和待填入真实雷达数据的 CSV 占位文件。
# 默认输出位于 data/calibration/，此文件目前没有接入真实雷达采集。
#
# 重要函数：
# - capture_intrinsic(cap, output_dir, target_count, pattern_size)：显示视频与
#   棋盘格检测结果，按空格保存检测成功的图像，直到达到数量或用户退出。
# - capture_joint(cap, output_dir, target_count)：按空格保存一张图像、一个
#   点云占位 CSV，并把时间与文件名写入 sync_log.csv。
# - main()：解析相机地址、模式、数量、棋盘格规格和输出目录，连接相机并
#   调用对应采集函数，结束后关闭视频与窗口。
#
# 联合模式的 CSV 只有格式和时间说明，使用前需要提供真实、时间对应的雷达数据。

"""
Capture calibration images from RTSP camera.

Usage:
    python capture_calibration.py [--url RTSP_URL] [--output DIR] [--count N] [--mode intrinsic|joint]

Modes:
    intrinsic:  Capture checkerboard images from different angles for intrinsic calibration.
    joint:      Capture paired (image + placeholder for pointcloud) frames for joint calibration.
"""
import argparse
import csv
import os
import time
from pathlib import Path

import cv2

if __package__:
    from .utils import RTSP_URL, connect_rtsp, find_corners, get_video_info, parse_pattern
else:
    from utils import RTSP_URL, connect_rtsp, find_corners, get_video_info, parse_pattern

PROJECT_ROOT = Path(__file__).resolve().parents[2]


def capture_intrinsic(cap, output_dir, target_count=20, pattern_size=(9, 6)):
    """Capture checkerboard images from different angles for intrinsic calibration."""
    os.makedirs(output_dir, exist_ok=True)
    saved = 0
    frame_idx = 0

    print(f"\n=== Intrinsic Calibration Capture ===")
    print(f"Target: {target_count} images with detected checkerboard ({pattern_size[0]}x{pattern_size[1]})")
    print("Move the checkerboard to different positions/angles. Press SPACE to save, 'q' to quit.\n")

    last_save_time = 0

    while saved < target_count:
        ret, frame = cap.read()
        if not ret:
            print("Cannot read frame")
            break

        frame_idx += 1
        display = frame.copy()

        # Try to find corners for visual feedback
        corners = find_corners(frame, pattern_size, refine=False)
        if corners is not None:
            cv2.drawChessboardCorners(display, pattern_size, corners, True)
            status = f"DETECTED - Press SPACE to save ({saved}/{target_count})"
            color = (0, 255, 0)
        else:
            status = f"No checkerboard found ({saved}/{target_count})"
            color = (0, 0, 255)

        cv2.putText(display, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
        cv2.putText(display, f"Frame: {frame_idx}", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        cv2.imshow("Calibration Capture", display)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            print("User quit")
            break
        elif key == ord(' ') and corners is not None:
            # Avoid saving too fast (same pose)
            now = time.time()
            if now - last_save_time < 1.0:
                continue
            last_save_time = now

            filename = os.path.join(output_dir, f"calib_{saved+1:03d}.png")
            cv2.imwrite(filename, frame)
            saved += 1
            print(f"Saved {filename} ({saved}/{target_count})")

    print(f"\nCapture complete: {saved} images saved to {output_dir}")
    return saved


def capture_joint(cap, output_dir, target_count=10):
    """Capture paired frames for joint calibration (image + pointcloud placeholder)."""
    img_dir = os.path.join(output_dir, "images")
    pc_dir = os.path.join(output_dir, "pointclouds")
    os.makedirs(img_dir, exist_ok=True)
    os.makedirs(pc_dir, exist_ok=True)

    # Sync log: record timestamps for aligning with radar data
    sync_log_path = os.path.join(output_dir, "sync_log.csv")
    with open(sync_log_path, "w", newline="", encoding="utf-8") as sync_log:
        saved = _capture_joint_loop(cap, img_dir, pc_dir, sync_log, target_count)

    print(f"\nCapture complete: {saved} pairs saved to {output_dir}")
    print(f"Sync log: {sync_log_path}")
    print("Remember to replace each .csv placeholder with real, time-matched radar/LiDAR data!")
    return saved


def _capture_joint_loop(cap, img_dir, pc_dir, sync_log, target_count):
    sync_writer = csv.writer(sync_log)
    # capture_time_ns：主机 Unix 纳秒时间，秒级的 capture_timestamp 不足以与 10 Hz 雷达对齐
    sync_writer.writerow(["capture_timestamp", "image_filename", "pointcloud_filename", "capture_time_ns"])
    saved = 0
    frame_idx = 0

    print(f"\n=== Joint Calibration Capture ===")
    print(f"Target: {target_count} paired frames")
    print("Place calibration board in shared camera-LiDAR view. Press SPACE to save pair, 'q' to quit.")
    print("NOTE: Pointcloud data must be provided separately (e.g. from LiDAR SDK).\n")

    while saved < target_count:
        ret, frame = cap.read()
        if not ret:
            print("Cannot read frame")
            break

        frame_idx += 1
        display = frame.copy()

        status = f"Press SPACE to save pair ({saved}/{target_count})"
        cv2.putText(display, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        cv2.putText(display, f"Frame: {frame_idx}", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        cv2.imshow("Joint Calibration Capture", display)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            print("User quit")
            break
        elif key == ord(' '):
            capture_time_ns = time.time_ns()
            timestamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(capture_time_ns / 1e9))
            img_file = os.path.join(img_dir, f"joint_{saved+1:03d}_{timestamp}.png")
            pc_file = os.path.join(pc_dir, f"joint_{saved+1:03d}_{timestamp}.csv")

            cv2.imwrite(img_file, frame)

            # Save placeholder file (user must replace it with real sensor data)
            with open(pc_file, "w", encoding="utf-8") as f:
                f.write("# Placeholder: replace with real, time-matched sensor data.\n")
                f.write("# mmWave radar: a radar log CSV with header timestamp,...,dist_long,dist_lat,...,height\n")
                f.write("# LiDAR: x,y,z,intensity per line\n")
                f.write(f"# Timestamp: {timestamp}  capture_time_ns: {capture_time_ns}\n")

            # Write sync log entry for radar time-alignment
            sync_writer.writerow([timestamp, os.path.basename(img_file), os.path.basename(pc_file),
                                  capture_time_ns])
            sync_log.flush()

            saved += 1
            print(f"Saved pair: {img_file} + {pc_file} ({saved}/{target_count})")
            print(f"  >>> Replace {pc_file} with real sensor data <<<")

    return saved


def main():
    parser = argparse.ArgumentParser(description="Capture calibration images from RTSP camera")
    parser.add_argument("--url", default=RTSP_URL,
                        help="RTSP URL (defaults to the RTSP_URL environment variable)")
    parser.add_argument("--output", default=str(PROJECT_ROOT / "data" / "calibration"), help="Output directory")
    parser.add_argument("--count", type=int, default=20, help="Number of images to capture")
    parser.add_argument("--mode", choices=["intrinsic", "joint"], default="intrinsic",
                        help="Capture mode: intrinsic (checkerboard) or joint (paired)")
    parser.add_argument("--pattern", type=parse_pattern, default=(9, 6),
                        help="Checkerboard inner corners, cols x rows")
    args = parser.parse_args()
    if "<" in args.url:
        parser.error("请用 --url 或环境变量 RTSP_URL 提供实际相机地址（当前是占位符）")

    cap = connect_rtsp(args.url)
    try:
        get_video_info(cap)
        if args.mode == "intrinsic":
            output_dir = os.path.join(args.output, "intrinsic_images")
            capture_intrinsic(cap, output_dir, args.count, args.pattern)
        else:
            output_dir = os.path.join(args.output, "joint_data")
            capture_joint(cap, output_dir, args.count)
    finally:
        # 中途出错或 Ctrl+C 也释放相机和窗口
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
