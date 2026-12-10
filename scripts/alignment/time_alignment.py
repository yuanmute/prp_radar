# 文件作用：读取标准雷达与相机会话，校正两种时钟的固定偏移和线性漂移，
# 按最近测量周期配对相机帧与雷达，统计时间窗口内周期并输出质量报告。
# 输入为会话 JSON/CSV；输出为 matches.csv、aligned_targets.csv 和报告 JSON。
#
# 重要类与方法：
# - ClockModel：保存雷达时钟换算到相机时钟的参考值与缩放系数。
# - ClockModel.radar_to_camera(timestamp)：将雷达整数纳秒时间换算到相机时间。
# - ClockModel.drift_ppm：把时钟缩放系数换算为 ppm 漂移量的只读属性。
# - ClockModel.reference_offset_ns：返回两个参考时刻读数之差，单位纳秒。
#
# 重要函数：
# - load_manifest(session_dir)：加载会话清单并检查格式版本与 streams 配置。
# - fit_clock_model(anchor_path)：用同步锚点估计固定偏移和漂移；单锚点只校正
#   偏移，没有可用锚点时返回不作校正的模型。
# - load_timed_records(path, id_column, timestamp_column)：检查必要字段，读取
#   具有编号和整数时间的记录，并按时间排序。
# - align_records(...)：逐帧寻找校正后最近的雷达周期，记录时间差、阈值状态
#   和窗口内周期，允许多个相机帧对应同一个雷达周期。
# - build_report(matches, clock_model)：统计匹配率、平均/中位/P95/最大时间差、
#   各状态数量及模型参数；模拟输入含参考事件时间时额外评价真实事件时间差。
# - write_matches(path, matches)：保存逐帧匹配表。
# - write_aligned_targets(target_path, output_path, matches)：将已匹配周期内的
#   全部目标展开到对应图像帧，保存目标配对表。
# - run_alignment(...)：组织读取、时钟拟合、匹配与文件输出，返回完整质量报告。
# - _read_csv(path) / _require_columns(...)：读取表格并检查必需列。
# - _empty_match(...)：构造缺少雷达记录时仍保留相机信息的匹配行。
# - _percentile(sorted_values, fraction)：对排序后的数值进行线性插值分位统计。
# - main()：读取会话、输出目录、匹配阈值、窗口和是否启用校正等命令行参数，
#   执行一次配准并打印报告。
#
# 本模块只处理已有文件；默认派生结果保存在所选会话的 derived/time_alignment/。

"""雷达与相机时间配准的离线核心工具。

本文件不访问摄像头或雷达硬件，只读取一次采集会话中的 CSV 文件，
完成时钟校正、最近时刻匹配、时间窗口聚合，并输出质量统计报告。
"""

from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import statistics
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Iterable


SCHEMA_VERSION = "1.0"


@dataclass(frozen=True)
class ClockModel:
    """把雷达时钟换算到相机时钟的线性模型。

    公式为：camera = camera_reference + scale * (radar - radar_reference)。
    scale 用来修正长期时钟漂移，两个 reference 用来修正固定时间偏移。
    """

    radar_reference_ns: int = 0
    camera_reference_ns: int = 0
    scale: float = 1.0
    anchor_count: int = 0

    def radar_to_camera(self, radar_timestamp_ns: int) -> int:
        return self.camera_reference_ns + round(
            (radar_timestamp_ns - self.radar_reference_ns) * self.scale
        )

    @property
    def drift_ppm(self) -> float:
        return (self.scale - 1.0) * 1_000_000.0

    @property
    def reference_offset_ns(self) -> int:
        return self.camera_reference_ns - self.radar_reference_ns


def _read_csv(path: Path) -> tuple[list[dict[str, str]], list[str]]:
    """读取 CSV，并保留原始列，便于后续输出完整配对数据。"""

    if not path.exists():
        raise FileNotFoundError(f"找不到 CSV 文件: {path}")

    with path.open("r", encoding="utf-8-sig", newline="") as file:
        reader = csv.DictReader(file)
        if not reader.fieldnames:
            raise ValueError(f"CSV 缺少表头: {path}")
        rows = list(reader)
        return rows, list(reader.fieldnames)


def _require_columns(path: Path, fieldnames: Iterable[str], required: Iterable[str]) -> None:
    missing = [name for name in required if name not in fieldnames]
    if missing:
        raise ValueError(f"{path} 缺少字段: {', '.join(missing)}")


def load_manifest(session_dir: Path) -> dict:
    """读取并验证会话清单，避免不同脚本各自猜测文件位置。"""

    manifest_path = session_dir / "session_manifest.json"
    if not manifest_path.exists():
        raise FileNotFoundError(f"找不到会话清单: {manifest_path}")

    with manifest_path.open("r", encoding="utf-8") as file:
        manifest = json.load(file)

    if manifest.get("schema_version") != SCHEMA_VERSION:
        raise ValueError(
            f"不支持的数据版本: {manifest.get('schema_version')!r}，"
            f"当前只支持 {SCHEMA_VERSION}"
        )
    if "streams" not in manifest:
        raise ValueError("session_manifest.json 缺少 streams 配置")
    return manifest


def fit_clock_model(anchor_path: Path | None) -> ClockModel:
    """根据时钟锚点估计雷达到相机的固定偏移与线性漂移。

    锚点表示同一个真实时刻在两个时钟中的读数。一个锚点只能校正固定偏移，
    两个及以上锚点才能同时估计漂移。没有锚点时返回恒等模型。
    """

    if anchor_path is None or not anchor_path.exists():
        return ClockModel()

    rows, fields = _read_csv(anchor_path)
    required = ("camera_timestamp_ns", "radar_timestamp_ns")
    _require_columns(anchor_path, fields, required)

    anchors = [
        (int(row["radar_timestamp_ns"]), int(row["camera_timestamp_ns"]))
        for row in rows
        if row["radar_timestamp_ns"] and row["camera_timestamp_ns"]
    ]
    if not anchors:
        return ClockModel()

    radar_reference, camera_reference = anchors[0]
    if len(anchors) == 1:
        return ClockModel(radar_reference, camera_reference, 1.0, 1)

    # 先减去大整数参考值再做回归，避免 Unix 纳秒时间戳转浮点数时损失精度。
    radar_offsets = [radar - radar_reference for radar, _ in anchors]
    camera_offsets = [camera - camera_reference for _, camera in anchors]
    mean_radar = statistics.fmean(radar_offsets)
    mean_camera = statistics.fmean(camera_offsets)
    denominator = sum((value - mean_radar) ** 2 for value in radar_offsets)
    if denominator == 0:
        return ClockModel(radar_reference, camera_reference, 1.0, len(anchors))

    scale = sum(
        (radar - mean_radar) * (camera - mean_camera)
        for radar, camera in zip(radar_offsets, camera_offsets)
    ) / denominator
    intercept = mean_camera - scale * mean_radar

    return ClockModel(
        radar_reference_ns=radar_reference,
        camera_reference_ns=camera_reference + round(intercept),
        scale=scale,
        anchor_count=len(anchors),
    )


def load_timed_records(
    path: Path,
    id_column: str,
    timestamp_column: str,
) -> list[dict[str, str]]:
    """读取带 ID 和纳秒时间戳的记录，并按时间排序。"""

    rows, fields = _read_csv(path)
    _require_columns(path, fields, (id_column, timestamp_column))

    valid_rows = []
    for row_number, row in enumerate(rows, start=2):
        if not row[id_column] or not row[timestamp_column]:
            continue
        try:
            row["_timestamp_ns"] = str(int(row[timestamp_column]))
        except ValueError as error:
            raise ValueError(
                f"{path} 第 {row_number} 行的 {timestamp_column} 不是整数纳秒"
            ) from error
        valid_rows.append(row)

    valid_rows.sort(key=lambda row: int(row["_timestamp_ns"]))
    return valid_rows


def align_records(
    camera_rows: list[dict[str, str]],
    radar_rows: list[dict[str, str]],
    clock_model: ClockModel,
    max_delta_ns: int,
    window_ns: int,
) -> list[dict[str, str | int | float]]:
    """逐帧寻找最近雷达周期，并统计时间窗口内的雷达周期。

    相机通常比雷达频率高，因此允许多个相机帧匹配到同一个雷达周期。
    超过 max_delta_ns 的最近记录会保留在结果中，但状态标为 outside_tolerance。
    """

    corrected_radar = [
        (clock_model.radar_to_camera(int(row["_timestamp_ns"])), row)
        for row in radar_rows
    ]
    corrected_radar.sort(key=lambda item: item[0])
    radar_times = [timestamp for timestamp, _ in corrected_radar]
    matches: list[dict[str, str | int | float]] = []

    for camera in camera_rows:
        camera_time = int(camera["_timestamp_ns"])
        window_left = bisect.bisect_left(radar_times, camera_time - window_ns)
        window_right = bisect.bisect_right(radar_times, camera_time + window_ns)
        window_rows = corrected_radar[window_left:window_right]
        window_ids = [row["cycle_id"] for _, row in window_rows]

        if not corrected_radar:
            matches.append(
                _empty_match(camera, camera_time, "no_radar", window_ids)
            )
            continue

        insert_at = bisect.bisect_left(radar_times, camera_time)
        candidate_indices = [
            index for index in (insert_at - 1, insert_at)
            if 0 <= index < len(corrected_radar)
        ]
        nearest_index = min(
            candidate_indices,
            key=lambda index: abs(radar_times[index] - camera_time),
        )
        corrected_time, radar = corrected_radar[nearest_index]
        delta_ns = corrected_time - camera_time
        status = "matched" if abs(delta_ns) <= max_delta_ns else "outside_tolerance"

        matches.append(
            {
                "frame_id": camera["frame_id"],
                "image_path": camera.get("image_path", ""),
                "camera_timestamp_ns": camera_time,
                "radar_cycle_id": radar["cycle_id"],
                "radar_timestamp_ns": int(radar["_timestamp_ns"]),
                "corrected_radar_timestamp_ns": corrected_time,
                "delta_ns": delta_ns,
                "abs_delta_ms": round(abs(delta_ns) / 1_000_000.0, 6),
                # 模拟数据可提供真实事件时间，用来揭示“时间差小但周期配错”的情况。
                "reference_abs_delta_ms": (
                    round(
                        abs(int(radar["reference_timestamp_ns"]) - camera_time)
                        / 1_000_000.0,
                        6,
                    )
                    if radar.get("reference_timestamp_ns")
                    else ""
                ),
                "window_cycle_ids": ";".join(window_ids),
                "window_count": len(window_ids),
                "status": status,
            }
        )

    return matches


def _empty_match(
    camera: dict[str, str],
    camera_time: int,
    status: str,
    window_ids: list[str],
) -> dict[str, str | int | float]:
    return {
        "frame_id": camera["frame_id"],
        "image_path": camera.get("image_path", ""),
        "camera_timestamp_ns": camera_time,
        "radar_cycle_id": "",
        "radar_timestamp_ns": "",
        "corrected_radar_timestamp_ns": "",
        "delta_ns": "",
        "abs_delta_ms": "",
        "reference_abs_delta_ms": "",
        "window_cycle_ids": ";".join(window_ids),
        "window_count": len(window_ids),
        "status": status,
    }


def _percentile(sorted_values: list[float], fraction: float) -> float | None:
    if not sorted_values:
        return None
    position = (len(sorted_values) - 1) * fraction
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return sorted_values[lower]
    weight = position - lower
    return sorted_values[lower] * (1 - weight) + sorted_values[upper] * weight


def build_report(
    matches: list[dict[str, str | int | float]],
    clock_model: ClockModel,
) -> dict:
    """根据配准结果生成便于论文和实验记录使用的质量指标。"""

    matched = [row for row in matches if row["status"] == "matched"]
    deltas = sorted(float(row["abs_delta_ms"]) for row in matched)
    reference_deltas = sorted(
        float(row["reference_abs_delta_ms"])
        for row in matched
        if row.get("reference_abs_delta_ms") != ""
    )
    total = len(matches)

    return {
        "schema_version": SCHEMA_VERSION,
        "camera_frame_count": total,
        "matched_frame_count": len(matched),
        "unmatched_frame_count": total - len(matched),
        "match_rate": round(len(matched) / total, 6) if total else 0.0,
        "mean_abs_delta_ms": round(statistics.fmean(deltas), 6) if deltas else None,
        "median_abs_delta_ms": round(statistics.median(deltas), 6) if deltas else None,
        "p95_abs_delta_ms": round(_percentile(deltas, 0.95), 6) if deltas else None,
        "max_abs_delta_ms": round(max(deltas), 6) if deltas else None,
        "simulation_reference": (
            {
                "mean_abs_delta_ms": round(statistics.fmean(reference_deltas), 6),
                "p95_abs_delta_ms": round(_percentile(reference_deltas, 0.95), 6),
                "max_abs_delta_ms": round(max(reference_deltas), 6),
            }
            if reference_deltas
            else None
        ),
        "status_counts": {
            status: sum(1 for row in matches if row["status"] == status)
            for status in ("matched", "outside_tolerance", "no_radar")
        },
        "clock_model": {
            **asdict(clock_model),
            "reference_offset_ms": round(clock_model.reference_offset_ns / 1_000_000.0, 6),
            "drift_ppm": round(clock_model.drift_ppm, 6),
        },
    }


def write_matches(path: Path, matches: list[dict[str, str | int | float]]) -> None:
    fieldnames = [
        "frame_id",
        "image_path",
        "camera_timestamp_ns",
        "radar_cycle_id",
        "radar_timestamp_ns",
        "corrected_radar_timestamp_ns",
        "delta_ns",
        "abs_delta_ms",
        "reference_abs_delta_ms",
        "window_cycle_ids",
        "window_count",
        "status",
    ]
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(matches)


def write_aligned_targets(
    target_path: Path,
    output_path: Path,
    matches: list[dict[str, str | int | float]],
) -> None:
    """把雷达目标展开到每个已匹配图像帧，形成可直接读取的配对表。"""

    targets, target_fields = _read_csv(target_path)
    _require_columns(target_path, target_fields, ("cycle_id", "target_id"))
    targets_by_cycle: dict[str, list[dict[str, str]]] = {}
    for target in targets:
        targets_by_cycle.setdefault(target["cycle_id"], []).append(target)

    prefix_fields = ["frame_id", "image_path", "abs_delta_ms"]
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("w", encoding="utf-8", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=prefix_fields + target_fields)
        writer.writeheader()
        for match in matches:
            if match["status"] != "matched":
                continue
            for target in targets_by_cycle.get(str(match["radar_cycle_id"]), []):
                writer.writerow(
                    {
                        "frame_id": match["frame_id"],
                        "image_path": match["image_path"],
                        "abs_delta_ms": match["abs_delta_ms"],
                        **target,
                    }
                )


def run_alignment(
    session_dir: Path,
    output_dir: Path | None = None,
    max_delta_ms: float = 60.0,
    window_ms: float = 100.0,
    use_clock_anchors: bool = True,
) -> dict:
    """执行一次完整离线配准，并返回质量报告。"""

    session_dir = session_dir.resolve()
    manifest = load_manifest(session_dir)
    streams = manifest["streams"]
    camera_config = streams["camera"]
    radar_config = streams["radar"]

    camera_path = session_dir / camera_config["frames_file"]
    radar_path = session_dir / radar_config["cycles_file"]
    target_path = session_dir / radar_config["targets_file"]
    anchor_name = manifest.get("clock_anchors_file")
    anchor_path = session_dir / anchor_name if use_clock_anchors and anchor_name else None

    camera_rows = load_timed_records(
        camera_path,
        id_column="frame_id",
        timestamp_column=camera_config["match_timestamp_column"],
    )
    radar_rows = load_timed_records(
        radar_path,
        id_column="cycle_id",
        timestamp_column=radar_config["match_timestamp_column"],
    )
    clock_model = fit_clock_model(anchor_path)
    matches = align_records(
        camera_rows,
        radar_rows,
        clock_model,
        max_delta_ns=round(max_delta_ms * 1_000_000),
        window_ns=round(window_ms * 1_000_000),
    )
    report = build_report(matches, clock_model)
    report["session_id"] = manifest.get("session_id", session_dir.name)
    report["configuration"] = {
        "max_delta_ms": max_delta_ms,
        "window_ms": window_ms,
        "clock_anchors_enabled": use_clock_anchors,
        "camera_timestamp_column": camera_config["match_timestamp_column"],
        "radar_timestamp_column": radar_config["match_timestamp_column"],
    }

    output_dir = output_dir or session_dir / "derived" / "time_alignment"
    write_matches(output_dir / "matches.csv", matches)
    write_aligned_targets(target_path, output_dir / "aligned_targets.csv", matches)
    with (output_dir / "alignment_report.json").open("w", encoding="utf-8") as file:
        json.dump(report, file, ensure_ascii=False, indent=2)

    return report


def main() -> None:
    parser = argparse.ArgumentParser(description="离线雷达-相机时间配准")
    parser.add_argument("--session", required=True, help="包含 session_manifest.json 的会话目录")
    parser.add_argument("--output", help="输出目录，默认写入会话的 derived/time_alignment")
    parser.add_argument("--max-delta-ms", type=float, default=60.0, help="允许的最大匹配时间差")
    parser.add_argument("--window-ms", type=float, default=100.0, help="每帧聚合雷达周期的时间窗口半径")
    parser.add_argument(
        "--without-clock-correction",
        action="store_true",
        help="忽略 clock_anchors.csv，用于生成未校正基线",
    )
    args = parser.parse_args()
    if args.max_delta_ms < 0 or args.window_ms < 0:
        parser.error("--max-delta-ms 和 --window-ms 不能为负数")

    try:
        report = run_alignment(
            session_dir=Path(args.session),
            output_dir=Path(args.output) if args.output else None,
            max_delta_ms=args.max_delta_ms,
            window_ms=args.window_ms,
            use_clock_anchors=not args.without_clock_correction,
        )
    except (FileNotFoundError, ValueError) as error:
        # 会话不完整或格式不符时给出一行说明，而不是整段 traceback
        sys.exit(f"[错误] {error}")
    except KeyError as error:
        sys.exit(f"[错误] session_manifest.json 缺少配置项 {error}")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
