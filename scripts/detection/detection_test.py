# 文件作用：使用本地 YOLOv8n 权重对 RTSP 相机画面执行目标检测，
# 展示或保存标注视频，并输出帧数、检测次数和耗时统计。
# 默认模型为 models/yolov8n.pt，视频输出到 data/raw/camera_videos/。
#
# 重要函数：
# - run_rtsp_detection(...)：创建输出目录并加载模型，重试连接 RTSP；按指定
#   检测频率执行推理和叠加，可显示窗口、保存检测帧及 FPS/耗时信息，达到
#   退出条件后释放相机、视频文件和窗口，并打印本次处理统计。
#
# - main()：命令行入口。--url（或环境变量 RTSP_URL）指定相机，--frequency 控制
#   每隔多少帧检测，--show 显示窗口，--no-save 不录制，--max-frames 控制无窗口
#   模式处理的帧数（默认 100，与原脚本一致）。
# 当前输出是标注视频与控制台统计，尚未输出检测框表或执行雷达融合。

import argparse
import os
import time
from datetime import datetime
from pathlib import Path

import cv2

PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_MODEL = PROJECT_ROOT / "models" / "yolov8n.pt"
DEFAULT_OUTPUT_DIR = PROJECT_ROOT / "data" / "raw" / "camera_videos"
RTSP_URL_PLACEHOLDER = "rtsp://<user>:<password>@<camera-ip>:554/<stream-path>"


def run_rtsp_detection(
        model_path=str(DEFAULT_MODEL),
        rtsp_url=RTSP_URL_PLACEHOLDER,
        detection_frequency=1,
        output_dir=str(DEFAULT_OUTPUT_DIR),
        show_window=True,
        save_video=True,
        display_fps=True,
        retry_limit=5,
        retry_delay=2,
        max_frames=0
):
    # 放在函数内导入：--help 和参数检查不必等待 ultralytics/torch 加载
    from ultralytics import YOLO

    os.makedirs(output_dir, exist_ok=True)
    model = YOLO(model_path)

    # 日志中隐藏 URL 里的用户名/密码
    print(f"Connecting to RTSP: {rtsp_url.rsplit('@', 1)[-1]}")
    for attempt in range(retry_limit):
        cap = cv2.VideoCapture(rtsp_url)
        if cap.isOpened():
            print(f"Connected (attempt {attempt + 1}/{retry_limit})")
            break
        else:
            cap.release()
            print(f"Failed (attempt {attempt + 1}/{retry_limit}), retry in {retry_delay}s...")
            time.sleep(retry_delay)
    else:
        print("Max retries reached, connection failed")
        return

    frame_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    frame_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = cap.get(cv2.CAP_PROP_FPS)
    print(f"Video: {frame_width}x{frame_height}, FPS={fps:.1f}")

    output_file = None
    out = None
    if save_video:
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        output_file = os.path.join(output_dir, f"output_{timestamp}.avi")
        fourcc = cv2.VideoWriter_fourcc(*'XVID')
        # RTSP 常报告 0 或异常 FPS，VideoWriter 用 0 FPS 会写出 0 帧文件，此时按 25 处理；
        # 只写入检测帧，所以输出帧率按检测频率折算，保证回放速度与实际一致。
        source_fps = fps if 0 < fps <= 120 else 25.0
        out = cv2.VideoWriter(output_file, fourcc, source_fps / detection_frequency,
                              (frame_width, frame_height))
        if not out.isOpened():
            print(f"Cannot open video writer: {output_file}")
            cap.release()
            return
        print(f"Output: {output_file}")

    frame_count = 0
    detection_count = 0
    total_detection_time = 0
    fps_history = []

    print("Processing stream...")
    if show_window:
        print("Press 'q' to quit")
    if max_frames > 0 and not show_window:
        print(f"Auto-exit after {max_frames} frames")

    try:
        while cap.isOpened():
            start_time = time.perf_counter()

            ret, frame = cap.read()
            if not ret:
                print("Cannot read frame, exiting...")
                break

            frame_count += 1

            # Auto-exit for headless mode
            if not show_window and max_frames > 0 and frame_count >= max_frames:
                print(f"Processed {frame_count} frames, auto-exiting")
                break

            # FPS：取最近 10 轮完整循环（读帧+检测+写入/显示）的平均值
            avg_fps = sum(fps_history) / len(fps_history) if fps_history else 0.0

            should_detect = frame_count % detection_frequency == 0

            if should_detect:
                detect_start = time.perf_counter()
                results = model(frame)
                detect_end = time.perf_counter()
                detection_time = detect_end - detect_start
                detection_count += 1
                total_detection_time += detection_time

                annotated_frame = results[0].plot()
                if annotated_frame is None:
                    annotated_frame = frame

                if display_fps:
                    cv2.putText(
                        annotated_frame,
                        f"FPS: {avg_fps:.1f} | Det: {detection_time * 1000:.1f}ms",
                        (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.7,
                        (0, 255, 0),
                        2
                    )
            else:
                annotated_frame = frame

            if save_video and should_detect:
                out.write(annotated_frame)

            if len(fps_history) >= 10:
                fps_history.pop(0)
            loop_time = time.perf_counter() - start_time
            fps_history.append(1 / loop_time if loop_time > 0 else 0)

            if show_window:
                cv2.imshow('Detection', annotated_frame)
                key = cv2.waitKey(1) & 0xFF
                if key == ord('q'):
                    print("User pressed 'q', exiting")
                    break
                # Check if window was closed by clicking X
                try:
                    if cv2.getWindowProperty('Detection', cv2.WND_PROP_VISIBLE) < 1:
                        print("Window closed, exiting")
                        break
                except cv2.error:
                    print("Window unavailable, exiting")
                    break

    except KeyboardInterrupt:
        print("Keyboard interrupt, exiting")
    finally:
        if cap:
            cap.release()
        if out:
            out.release()
        if show_window:
            cv2.destroyAllWindows()

        print("\n--- Stats ---")
        print(f"Total frames: {frame_count}")
        print(f"Detections: {detection_count}")
        if detection_count > 0:
            print(f"Avg detection: {total_detection_time / detection_count * 1000:.1f}ms/frame")
        if output_file and os.path.exists(output_file):
            file_size = os.path.getsize(output_file) / (1024 * 1024)
            print(f"Output: {output_file} ({file_size:.2f} MB)")
        print("Done")


def main():
    parser = argparse.ArgumentParser(description="RTSP 相机 YOLO 目标检测")
    parser.add_argument("--url", default=os.environ.get("RTSP_URL", RTSP_URL_PLACEHOLDER),
                        help="RTSP 地址；不传时读取环境变量 RTSP_URL")
    parser.add_argument("--model", default=str(DEFAULT_MODEL), help="YOLO 权重路径")
    parser.add_argument("--output-dir", default=str(DEFAULT_OUTPUT_DIR), help="标注视频输出目录")
    parser.add_argument("--frequency", type=int, default=2, help="每 N 帧检测一次（默认 2）")
    parser.add_argument("--max-frames", type=int, default=100,
                        help="无窗口模式下处理多少帧后退出，0 表示不限（默认 100）")
    parser.add_argument("--show", action="store_true", help="显示检测窗口（按 q 退出）")
    parser.add_argument("--no-save", action="store_true", help="不保存标注视频")
    args = parser.parse_args()
    if args.frequency < 1:
        parser.error("--frequency 必须 >= 1")
    if "<" in args.url:
        parser.error("请用 --url 或环境变量 RTSP_URL 提供实际相机地址（当前是占位符）")
    if not os.path.exists(args.model):
        parser.error(f"找不到模型权重：{args.model}")

    run_rtsp_detection(
        model_path=args.model,
        rtsp_url=args.url,
        detection_frequency=args.frequency,
        output_dir=args.output_dir,
        show_window=args.show,
        save_video=not args.no_save,
        max_frames=args.max_frames,
    )


if __name__ == "__main__":
    main()
