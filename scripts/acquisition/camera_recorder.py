# 文件作用：从 RTSP 相机逐帧录制图像，并为每帧记录主机接收时间（Unix 纳秒），
# 输出标准会话的相机部分：camera/frames/*.jpg 与 camera/camera_frames.csv，
# 供 radar_log_to_session.py 与 time_alignment.py 使用。
#
# 重要类与函数：
# - FrameGrabber：后台线程持续 cap.read()，读到帧立刻打主机时间戳并放入队列。
#   持续取帧可避免 OpenCV 内部缓冲积压，使时间戳尽量贴近帧到达时刻；
#   写盘慢于取帧时丢弃最旧的帧并计数，不阻塞取帧。
# - FrameLog：按会话格式写图像与 camera_frames.csv，每帧落盘后刷新，
#   中途断电或 Ctrl+C 也能保留已录部分。
# - record(...)：组织连接、录制、停止条件（时长/帧数/Ctrl+C）与统计，
#   并写入 camera/camera_meta.json（不含账号密码）。
# - main()：命令行入口。
#
# 时间说明：host_timestamp_ns 是本机收到解码帧的时间，包含相机编码、网络与解码延迟；
# 雷达日志的 host_timestamp_ns 同样是本机接收时间，两者同一时钟，可直接配准，
# 但固定的延迟差需要用运动目标或闪光等事件另行标定。source_timestamp_ns 暂留空
# （RTSP 流时间戳经 OpenCV 不可靠获取），stream_pos_ms 仅作参考。

"""RTSP 相机逐帧录制，生成标准会话的相机帧表。"""

from __future__ import annotations

import argparse
import csv
import json
import os
import queue
import threading
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_URL = "rtsp://<user>:<password>@<camera-ip>:554/<stream-path>"
FRAME_FIELDS = ["frame_id", "source_timestamp_ns", "host_timestamp_ns", "image_path", "stream_pos_ms"]


def redact_url(url: str) -> str:
    """去掉 URL 中的用户名和密码，用于日志与元数据。"""
    if "://" not in url:
        return url
    scheme, rest = url.split("://", 1)
    # 只在主机部分找 @，密码里含 @ 时也不会漏出后半段
    authority, slash, path = rest.partition("/")
    return f"{scheme}://{authority.rsplit('@', 1)[-1]}{slash}{path}"


class FrameLog:
    """按标准会话格式保存相机帧与帧表。"""

    def __init__(self, session_dir: Path, image_format: str = "jpg", jpeg_quality: int = 95):
        self.session_dir = session_dir
        self.frames_dir = session_dir / "camera" / "frames"
        self.frames_dir.mkdir(parents=True, exist_ok=True)
        self.image_format = image_format
        self.jpeg_quality = jpeg_quality
        self.csv_path = session_dir / "camera" / "camera_frames.csv"
        self._file = self.csv_path.open("w", encoding="utf-8", newline="")
        self._writer = csv.DictWriter(self._file, fieldnames=FRAME_FIELDS)
        self._writer.writeheader()
        self.count = 0

    def write(self, frame, host_timestamp_ns: int, stream_pos_ms: float | None = None,
              imwrite=None) -> str:
        frame_id = f"frame_{self.count:06d}"
        relative = Path("camera") / "frames" / f"{frame_id}.{self.image_format}"
        if imwrite is None:
            import cv2
            params = [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality] if self.image_format == "jpg" else []
            ok = cv2.imwrite(str(self.session_dir / relative), frame, params)
        else:
            ok = imwrite(str(self.session_dir / relative), frame)
        if not ok:
            raise OSError(f"无法写入图像: {self.session_dir / relative}")
        self._writer.writerow(
            {
                "frame_id": frame_id,
                "source_timestamp_ns": "",
                "host_timestamp_ns": host_timestamp_ns,
                "image_path": relative.as_posix(),
                "stream_pos_ms": "" if stream_pos_ms is None else round(stream_pos_ms, 3),
            }
        )
        self._file.flush()
        self.count += 1
        return frame_id

    def close(self) -> None:
        self._file.close()


class FrameGrabber(threading.Thread):
    """后台持续取帧，取到即打时间戳；队列满时丢弃最旧帧。"""

    # 3072x2048 的帧约 18 MB，16 帧缓冲约 300 MB；写盘跟不上时宁可丢帧（计入 dropped）
    def __init__(self, cap, max_queue: int = 16):
        super().__init__(daemon=True)
        self.cap = cap
        self.frames: queue.Queue = queue.Queue(maxsize=max_queue)
        self.stop_event = threading.Event()
        self.dropped = 0
        self.read_failures = 0

    def run(self) -> None:
        import cv2
        while not self.stop_event.is_set():
            ok, frame = self.cap.read()
            host_ns = time.time_ns()
            if not ok:
                self.read_failures += 1
                if self.read_failures >= 50:
                    break
                time.sleep(0.02)
                continue
            self.read_failures = 0
            item = (host_ns, self.cap.get(cv2.CAP_PROP_POS_MSEC), frame)
            try:
                self.frames.put_nowait(item)
            except queue.Full:
                try:
                    self.frames.get_nowait()
                    self.dropped += 1
                except queue.Empty:
                    pass
                self.frames.put_nowait(item)
        self.stop_event.set()


def record(url: str, session_dir: Path, duration_s: float = 0.0, max_frames: int = 0,
           every: int = 1, image_format: str = "jpg", show: bool = False) -> dict:
    import cv2

    print(f"Connecting to RTSP: {redact_url(url)}")
    cap = None
    for attempt in range(5):
        cap = cv2.VideoCapture(url)
        if cap.isOpened():
            break
        print(f"Failed (attempt {attempt + 1}/5), retry in 2s...")
        time.sleep(2)
    else:
        raise RuntimeError(f"无法连接相机: {redact_url(url)}")

    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    reported_fps = cap.get(cv2.CAP_PROP_FPS)
    log = FrameLog(session_dir, image_format)
    grabber = FrameGrabber(cap)
    grabber.start()

    received = 0
    start_ns = time.time_ns()
    first_ns = last_ns = None
    print(f"Recording {width}x{height} to {session_dir}  (Ctrl+C 停止)")
    try:
        while True:
            if duration_s and time.time_ns() - start_ns >= duration_s * 1e9:
                break
            if max_frames and log.count >= max_frames:
                break
            try:
                host_ns, pos_ms, frame = grabber.frames.get(timeout=0.5)
            except queue.Empty:
                if grabber.stop_event.is_set():
                    print("相机读帧连续失败，停止录制")
                    break
                continue
            received += 1
            if (received - 1) % every:
                continue
            log.write(frame, host_ns, pos_ms)
            first_ns = first_ns or host_ns
            last_ns = host_ns
            if show:
                cv2.imshow("camera_recorder", frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
            if log.count % 100 == 0:
                print(f"  {log.count} frames, dropped {grabber.dropped}")
    except KeyboardInterrupt:
        print("\n手动停止录制")
    finally:
        grabber.stop_event.set()
        grabber.join(timeout=2)
        cap.release()
        log.close()
        if show:
            cv2.destroyAllWindows()

    if grabber.dropped:
        print(f"[警告] 写盘跟不上取帧，丢弃了 {grabber.dropped} 帧；可用 --every 降低保存频率")
    span_s = (last_ns - first_ns) / 1e9 if first_ns and last_ns and last_ns > first_ns else 0.0
    meta = {
        "url": redact_url(url),
        "width": width,
        "height": height,
        "reported_fps": reported_fps,
        "saved_frames": log.count,
        "received_frames": received,
        "save_every": every,
        "dropped_frames": grabber.dropped,
        "first_host_timestamp_ns": first_ns,
        "last_host_timestamp_ns": last_ns,
        "measured_saved_fps": round((log.count - 1) / span_s, 3) if span_s else None,
        "timestamp_note": "host_timestamp_ns = 主机收到解码帧的时间（Unix 纳秒）",
    }
    with (session_dir / "camera" / "camera_meta.json").open("w", encoding="utf-8") as file:
        json.dump(meta, file, ensure_ascii=False, indent=2)
    return meta


def main() -> None:
    parser = argparse.ArgumentParser(description="RTSP 相机逐帧录制（标准会话格式）")
    parser.add_argument("--url", default=os.environ.get("RTSP_URL", DEFAULT_URL),
                        help="RTSP 地址；不传时读取环境变量 RTSP_URL")
    parser.add_argument("--session", default=None,
                        help="会话目录，默认 data/sessions/<当前时间>")
    parser.add_argument("--duration", type=float, default=0.0, help="录制时长（秒），0 表示直到 Ctrl+C")
    parser.add_argument("--max-frames", type=int, default=0, help="最多保存帧数，0 表示不限")
    parser.add_argument("--every", type=int, default=1, help="每 N 帧保存一帧（降低磁盘占用）")
    parser.add_argument("--format", choices=["jpg", "png"], default="jpg", help="图像格式")
    parser.add_argument("--show", action="store_true", help="显示预览窗口（按 q 停止）")
    args = parser.parse_args()

    if args.every < 1:
        parser.error("--every 必须 >= 1")
    if "<" in args.url:
        parser.error("请用 --url 或环境变量 RTSP_URL 提供实际相机地址（当前是占位符）")
    session_dir = Path(args.session) if args.session else (
        PROJECT_ROOT / "data" / "sessions" / time.strftime("%Y%m%d_%H%M%S"))
    meta = record(args.url, session_dir, args.duration, args.max_frames,
                  args.every, args.format, args.show)
    print(json.dumps(meta, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
