# 文件作用：生成不依赖真实设备的雷达与相机模拟会话，用于验证时钟校正、
# 时间配准及会话文件组织。可控制时长、采样频率、时钟偏移/漂移和丢帧比例。
# 输出包含相机帧表、雷达周期/目标表、时钟锚点、会话清单和模拟标准答案。
#
# 重要函数：
# - generate_session(...)：按给定参数和随机种子生成完整、可复现的模拟会话，
#   保存所有输入文件，并返回真实偏移、漂移和生成数量供验证使用。
# - _write_csv(path, fieldnames, rows)：创建父目录，按指定表头保存 CSV 记录。
# - _write_tiny_pgm(path, value)：写入合法的 1×1 灰度 PGM 图像，无需图像库；
#   这些占位帧用于检查文件关联，不是真实场景或训练图像。
# - main()：读取命令行模拟参数，调用 generate_session() 并打印生成统计。
#
# 默认会话目录为 data/sessions/simulated_demo/，所有模拟时间戳用整数纳秒保存。

"""生成无需实体设备的雷达-相机模拟会话。

模拟数据包含相机帧、雷达周期、雷达目标和时钟锚点，可用于验证整个
时间配准流程。生成的 1x1 PGM 图片仅用于检查文件关联，不代表真实图像。
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import random
from pathlib import Path

if __package__:
    from .time_alignment import SCHEMA_VERSION
else:
    from time_alignment import SCHEMA_VERSION


DEFAULT_START_NS = 1_700_000_000_000_000_000


def _write_csv(path: Path, fieldnames: list[str], rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def _write_tiny_pgm(path: Path, value: int) -> None:
    """写入一个合法的极小灰度图，避免模拟数据依赖 OpenCV 或 Pillow。"""

    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(b"P5\n1 1\n255\n" + bytes([value % 256]))


def generate_session(
    output_dir: Path,
    duration_s: float = 10.0,
    camera_fps: float = 30.0,
    radar_hz: float = 10.0,
    radar_offset_ms: float = 80.0,
    radar_drift_ppm: float = 120.0,
    drop_rate: float = 0.03,
    seed: int = 42,
    start_ns: int = DEFAULT_START_NS,
) -> dict:
    """生成可复现会话，并返回用于测试的真实参数。"""

    if duration_s <= 0 or camera_fps <= 0 or radar_hz <= 0:
        raise ValueError("duration、camera_fps 和 radar_hz 必须大于 0")
    if not 0 <= drop_rate < 1:
        raise ValueError("drop_rate 必须在 [0, 1) 范围内")

    rng = random.Random(seed)
    camera_period_ns = round(1_000_000_000 / camera_fps)
    radar_period_ns = round(1_000_000_000 / radar_hz)
    duration_ns = round(duration_s * 1_000_000_000)
    radar_clock_scale = 1.0 + radar_drift_ppm / 1_000_000.0
    radar_offset_ns = round(radar_offset_ms * 1_000_000)

    camera_rows = []
    frame_index = 0
    true_time = start_ns
    while true_time < start_ns + duration_ns:
        if rng.random() >= drop_rate:
            frame_id = f"frame_{frame_index:06d}"
            relative_image = Path("camera") / "frames" / f"{frame_id}.pgm"
            _write_tiny_pgm(output_dir / relative_image, frame_index)
            camera_rows.append(
                {
                    "frame_id": frame_id,
                    "source_timestamp_ns": true_time,
                    "host_timestamp_ns": true_time + rng.randint(2_000_000, 8_000_000),
                    "image_path": relative_image.as_posix(),
                }
            )
        frame_index += 1
        true_time = start_ns + frame_index * camera_period_ns

    radar_rows = []
    target_rows = []
    anchor_rows = []
    cycle_index = 0
    true_time = start_ns
    while true_time < start_ns + duration_ns:
        if rng.random() >= drop_rate:
            cycle_id = f"cycle_{cycle_index:06d}"
            elapsed_ns = true_time - start_ns
            radar_source_ns = (
                start_ns
                + radar_offset_ns
                + round(elapsed_ns * radar_clock_scale)
            )
            radar_rows.append(
                {
                    "cycle_id": cycle_id,
                    "source_timestamp_ns": radar_source_ns,
                    "host_timestamp_ns": true_time + rng.randint(4_000_000, 12_000_000),
                    # 仅模拟会话具有真实事件时间，真实采集数据不能伪造此字段。
                    "reference_timestamp_ns": true_time,
                }
            )

            # 每个周期生成三个平滑运动目标，方便后续扩展运动相关配准算法。
            elapsed_s = elapsed_ns / 1_000_000_000.0
            for target_id in range(3):
                dist_long = 8.0 + target_id * 5.0 + 0.4 * elapsed_s
                dist_lat = (target_id - 1) * 2.0 + math.sin(elapsed_s + target_id)
                target_rows.append(
                    {
                        "cycle_id": cycle_id,
                        "target_id": target_id,
                        "dist_long_m": round(dist_long, 6),
                        "dist_lat_m": round(dist_lat, 6),
                        "height_m": round(0.8 + target_id * 0.2, 6),
                        "vrel_long_mps": 0.4,
                        "rcs_db": 15 + target_id * 3,
                    }
                )

            # 每秒保留一个同源时刻锚点，用于估计固定偏移和时钟漂移。
            if cycle_index % max(1, round(radar_hz)) == 0:
                anchor_rows.append(
                    {
                        "camera_timestamp_ns": true_time,
                        "radar_timestamp_ns": radar_source_ns,
                    }
                )
        cycle_index += 1
        true_time = start_ns + cycle_index * radar_period_ns

    _write_csv(
        output_dir / "camera" / "camera_frames.csv",
        ["frame_id", "source_timestamp_ns", "host_timestamp_ns", "image_path"],
        camera_rows,
    )
    _write_csv(
        output_dir / "radar" / "radar_cycles.csv",
        [
            "cycle_id",
            "source_timestamp_ns",
            "host_timestamp_ns",
            "reference_timestamp_ns",
        ],
        radar_rows,
    )
    _write_csv(
        output_dir / "radar" / "radar_targets.csv",
        [
            "cycle_id",
            "target_id",
            "dist_long_m",
            "dist_lat_m",
            "height_m",
            "vrel_long_mps",
            "rcs_db",
        ],
        target_rows,
    )
    _write_csv(
        output_dir / "clock_anchors.csv",
        ["camera_timestamp_ns", "radar_timestamp_ns"],
        anchor_rows,
    )

    manifest = {
        "schema_version": SCHEMA_VERSION,
        "session_id": output_dir.name,
        "description": "离线模拟雷达-相机采集会话",
        "time_unit": "nanosecond",
        "streams": {
            "camera": {
                "frames_file": "camera/camera_frames.csv",
                "match_timestamp_column": "source_timestamp_ns",
            },
            "radar": {
                "cycles_file": "radar/radar_cycles.csv",
                "targets_file": "radar/radar_targets.csv",
                "match_timestamp_column": "source_timestamp_ns",
            },
        },
        "clock_anchors_file": "clock_anchors.csv",
    }
    output_dir.mkdir(parents=True, exist_ok=True)
    with (output_dir / "session_manifest.json").open("w", encoding="utf-8") as file:
        json.dump(manifest, file, ensure_ascii=False, indent=2)

    truth = {
        "radar_clock_offset_ms": radar_offset_ms,
        "radar_clock_drift_ppm": radar_drift_ppm,
        "camera_frame_count": len(camera_rows),
        "radar_cycle_count": len(radar_rows),
        "radar_target_count": len(target_rows),
    }
    with (output_dir / "simulation_truth.json").open("w", encoding="utf-8") as file:
        json.dump(truth, file, ensure_ascii=False, indent=2)
    return truth


def main() -> None:
    parser = argparse.ArgumentParser(description="生成雷达-相机离线模拟会话")
    parser.add_argument("--output", default=str(Path(__file__).resolve().parents[2] / "data" / "sessions" / "simulated_demo"), help="模拟会话输出目录")
    parser.add_argument("--duration", type=float, default=10.0, help="模拟时长，单位秒")
    parser.add_argument("--camera-fps", type=float, default=30.0, help="相机帧率")
    parser.add_argument("--radar-hz", type=float, default=10.0, help="雷达测量频率")
    parser.add_argument("--radar-offset-ms", type=float, default=80.0, help="雷达时钟固定偏移")
    parser.add_argument("--radar-drift-ppm", type=float, default=120.0, help="雷达时钟漂移")
    parser.add_argument("--drop-rate", type=float, default=0.03, help="模拟丢帧比例")
    parser.add_argument("--seed", type=int, default=42, help="随机种子")
    args = parser.parse_args()

    truth = generate_session(
        output_dir=Path(args.output),
        duration_s=args.duration,
        camera_fps=args.camera_fps,
        radar_hz=args.radar_hz,
        radar_offset_ms=args.radar_offset_ms,
        radar_drift_ppm=args.radar_drift_ppm,
        drop_rate=args.drop_rate,
        seed=args.seed,
    )
    print(json.dumps(truth, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
