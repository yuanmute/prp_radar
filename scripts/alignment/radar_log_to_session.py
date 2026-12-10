# 文件作用：把采集脚本输出的雷达日志（data/raw/radar_logs/*_radar_log.csv）
# 转换成 time_alignment.py 使用的标准会话格式：radar/radar_cycles.csv、
# radar/radar_targets.csv 和 session_manifest.json。只用 Python 标准库。
#
# 重要函数：
# - parse_host_time_ns(row)：优先读取 host_timestamp_ns 列；历史日志只有毫秒文本
#   时间，按本机本地时区换算为 Unix 纳秒（精度仅 1 ms）。
# - is_legacy_padding_row(row)：识别旧日志中由 0xCC 补齐槽产生的假目标，转换时剔除。
# - split_cycles(rows)：把逐目标记录分成测量周期。有 meas_counter 时按计数变化分周期；
#   历史日志没有计数，按 cluster_id 不再递增（每周期从 0 重新编号）分周期。
# - build_session_tables(rows)：生成周期表与目标表，周期时间取周期内第一个目标的
#   主机接收时间，设备时间（若有）换算成纳秒另列保存。
# - write_manifest(session_dir, ...)：写入或更新会话清单；相机与雷达默认都用主机
#   接收时间 host_timestamp_ns 匹配（同一台电脑的时钟，无需时钟锚点）。
# - convert(log_path, session_dir, ...)：完成一次转换并返回统计与警告。
# - main()：命令行入口。
#
# 典型流程（同一台电脑上同时运行）：
#   python scripts/acquisition/camera_recorder.py --session data/sessions/S1 --duration 120
#   python scripts/acquisition/udp_receiver.py --duration 120
#   python scripts/alignment/radar_log_to_session.py data/raw/radar_logs/<日志>.csv --session data/sessions/S1
#   python scripts/alignment/time_alignment.py --session data/sessions/S1

"""把雷达采集日志转换为标准会话格式。"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import statistics
import sys
from datetime import datetime
from pathlib import Path

if __package__:
    from .time_alignment import SCHEMA_VERSION
else:
    from time_alignment import SCHEMA_VERSION


CYCLE_FIELDS = [
    "cycle_id",
    "host_timestamp_ns",
    "source_timestamp_ns",
    "meas_counter",
    "target_count",
    "host_spread_ms",
]
TARGET_FIELDS = [
    "cycle_id",
    "target_id",
    "dist_long_m",
    "dist_lat_m",
    "height_m",
    "vrel_long_mps",
    "rcs_db",
    "radial_distance_m",
    "angle_deg",
    "dyn_prop",
    "host_timestamp_ns",
]


def parse_host_time_ns(row: dict[str, str]) -> int:
    """读取主机接收时间（Unix 纳秒）。"""

    value = (row.get("host_timestamp_ns") or "").strip()
    if value:
        return int(value)
    # 历史日志：本地时间文本，毫秒精度
    local = datetime.strptime(row["timestamp"].strip(), "%Y-%m-%d %H:%M:%S.%f")
    return round(local.timestamp() * 1000) * 1_000_000


def is_legacy_padding_row(row: dict[str, str]) -> bool:
    """旧解码把 8 个 0xCC 的补齐槽解成 cluster_id=204、dist_long=227.65、dist_lat=11.4。"""
    try:
        return (int(row["cluster_id"]) == 204
                and abs(float(row["dist_long"]) - 227.65) < 1e-6
                and abs(float(row["dist_lat"]) - 11.4) < 1e-6)
    except (KeyError, ValueError):
        return False


def split_cycles(rows: list[dict[str, str]]) -> tuple[list[list[dict[str, str]]], str]:
    """按测量周期分组，返回 (周期列表, 使用的分周期方法)。"""

    use_counter = bool(rows) and all((row.get("meas_counter") or "").strip() for row in rows)
    method = "meas_counter" if use_counter else "cluster_id_reset"

    cycles: list[list[dict[str, str]]] = []
    previous_key = None
    previous_id = None
    for row in rows:
        cluster_id = int(row["cluster_id"])
        if use_counter:
            key = row["meas_counter"].strip()
            new_cycle = key != previous_key
            previous_key = key
        else:
            new_cycle = previous_id is None or cluster_id <= previous_id
        previous_id = cluster_id
        if new_cycle:
            cycles.append([])
        cycles[-1].append(row)
    return cycles, method


def build_session_tables(
    rows: list[dict[str, str]],
) -> tuple[list[dict], list[dict], str]:
    cycles, method = split_cycles(rows)
    cycle_rows: list[dict] = []
    target_rows: list[dict] = []
    for index, cycle in enumerate(cycles):
        cycle_id = f"cycle_{index:06d}"
        host_times = [parse_host_time_ns(row) for row in cycle]
        device_us = (cycle[0].get("device_timestamp_us") or "").strip()
        cycle_rows.append(
            {
                "cycle_id": cycle_id,
                "host_timestamp_ns": min(host_times),
                # 设备时间是设备自身时钟（多为上电后计时），不能直接与相机主机时间比较
                "source_timestamp_ns": int(device_us) * 1000 if device_us else "",
                "meas_counter": (cycle[0].get("meas_counter") or "").strip(),
                "target_count": len(cycle),
                "host_spread_ms": round((max(host_times) - min(host_times)) / 1_000_000, 3),
            }
        )
        for row, host_ns in zip(cycle, host_times):
            target_rows.append(
                {
                    "cycle_id": cycle_id,
                    "target_id": row["cluster_id"],
                    "dist_long_m": row["dist_long"],
                    "dist_lat_m": row["dist_lat"],
                    "height_m": row["height"],
                    "vrel_long_mps": row["vrel_long"],
                    "rcs_db": row["rcs"],
                    "radial_distance_m": row.get("radial_distance", ""),
                    "angle_deg": row.get("angle", ""),
                    "dyn_prop": row.get("dyn_prop", ""),
                    "host_timestamp_ns": host_ns,
                }
            )
    return cycle_rows, target_rows, method


def _write_csv(path: Path, fieldnames: list[str], rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as file:
        for chunk in iter(lambda: file.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def write_manifest(
    session_dir: Path,
    radar_source: dict,
    radar_match_column: str = "host_timestamp_ns",
    camera_match_column: str = "host_timestamp_ns",
) -> dict:
    """写入或更新 session_manifest.json，保留已有字段（如描述、相机信息）。"""

    manifest_path = session_dir / "session_manifest.json"
    manifest: dict = {}
    if manifest_path.exists():
        with manifest_path.open("r", encoding="utf-8") as file:
            manifest = json.load(file)

    manifest["schema_version"] = SCHEMA_VERSION
    manifest.setdefault("session_id", session_dir.name)
    manifest.setdefault("description", "真实雷达-相机采集会话")
    manifest["time_unit"] = "nanosecond"
    streams = manifest.setdefault("streams", {})
    camera = streams.setdefault("camera", {})
    camera.setdefault("frames_file", "camera/camera_frames.csv")
    camera["match_timestamp_column"] = camera_match_column
    streams["radar"] = {
        "cycles_file": "radar/radar_cycles.csv",
        "targets_file": "radar/radar_targets.csv",
        "match_timestamp_column": radar_match_column,
    }
    if radar_match_column == "host_timestamp_ns" and camera_match_column == "host_timestamp_ns":
        manifest["time_basis"] = (
            "host_receive：两路都用同一台电脑的接收时间，不需要时钟锚点；"
            "结果包含各自的传输/缓冲延迟差，应在报告中注明。"
        )
    manifest.setdefault("clock_anchors_file", "clock_anchors.csv")
    manifest.setdefault("sources", {})["radar_log"] = radar_source

    session_dir.mkdir(parents=True, exist_ok=True)
    with manifest_path.open("w", encoding="utf-8") as file:
        json.dump(manifest, file, ensure_ascii=False, indent=2)
    return manifest


def convert(
    log_path: Path,
    session_dir: Path,
    radar_match_column: str = "host_timestamp_ns",
) -> dict:
    """转换一份雷达日志，返回统计与警告。"""

    with log_path.open("r", encoding="utf-8-sig", newline="") as file:
        reader = csv.DictReader(file)
        fields = reader.fieldnames or []
        missing = [name for name in ("timestamp", "cluster_id", "dist_long", "dist_lat",
                                     "height", "vrel_long", "rcs") if name not in fields]
        if missing:
            raise ValueError(f"{log_path} 缺少字段: {', '.join(missing)}")
        rows = list(reader)
    if not rows:
        raise ValueError(f"{log_path} 没有目标记录")

    padding_rows = 0
    if "decoder_version" not in fields:
        # 统一解码前的日志把 CANFD 的 0xCC 补齐槽也写成了目标，这里剔除
        kept = [row for row in rows if not is_legacy_padding_row(row)]
        padding_rows = len(rows) - len(kept)
        rows = kept
        if not rows:
            raise ValueError(f"{log_path} 剔除 0xCC 补齐记录后没有目标")

    cycle_rows, target_rows, method = build_session_tables(rows)
    _write_csv(session_dir / "radar" / "radar_cycles.csv", CYCLE_FIELDS, cycle_rows)
    _write_csv(session_dir / "radar" / "radar_targets.csv", TARGET_FIELDS, target_rows)

    warnings: list[str] = []
    if "decoder_version" not in fields:
        warnings.append("日志没有 decoder_version 列，是统一解码前的旧日志：速度、高度、"
                        "动态属性解码可能有误，只适合检查时间结构。")
        if padding_rows:
            warnings.append(f"已剔除 {padding_rows} 条 0xCC 补齐产生的假目标"
                            "（cluster_id=204、dist_long=227.65）。")
    if "host_timestamp_ns" not in fields:
        warnings.append("日志没有 host_timestamp_ns 列，主机时间来自毫秒文本并按本机时区换算，精度 1 ms。")
    if radar_match_column == "source_timestamp_ns" and not any(r["source_timestamp_ns"] for r in cycle_rows):
        warnings.append("选择了设备时间匹配，但日志没有 device_timestamp_us。")

    starts = [row["host_timestamp_ns"] for row in cycle_rows]
    periods = [(b - a) / 1_000_000 for a, b in zip(starts, starts[1:])]
    spreads = [row["host_spread_ms"] for row in cycle_rows]
    median_period = statistics.median(periods) if periods else None
    median_spread = statistics.median(spreads)
    # 周期内目标的接收时间跨度接近周期本身，说明接收端积压，主机时间不可信
    if median_period and median_spread > 0.5 * median_period:
        warnings.append(f"周期内接收时间跨度中位数 {median_spread:.1f} ms，接近周期 "
                        f"{median_period:.1f} ms：采集端可能积压，主机时间滞后于实际测量。")

    write_manifest(
        session_dir,
        radar_source={
            "path": log_path.name,
            "sha256": _sha256(log_path),
            "cycle_split_method": method,
            "decoder_version": rows[0].get("decoder_version", "") or "legacy",
        },
        radar_match_column=radar_match_column,
    )
    if not (session_dir / "camera" / "camera_frames.csv").exists():
        warnings.append("会话中还没有 camera/camera_frames.csv，请用 camera_recorder.py 录制后再做时间配准。")

    return {
        "session_dir": str(session_dir),
        "cycle_split_method": method,
        "cycle_count": len(cycle_rows),
        "target_count": len(target_rows),
        "removed_padding_rows": padding_rows,
        "duration_s": round((starts[-1] - starts[0]) / 1e9, 3),
        "median_cycle_period_ms": round(median_period, 3) if median_period else None,
        "median_targets_per_cycle": statistics.median(r["target_count"] for r in cycle_rows),
        "median_host_spread_ms": median_spread,
        "warnings": warnings,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="雷达日志 → 标准会话格式")
    parser.add_argument("radar_log", help="采集脚本输出的 *_radar_log.csv")
    parser.add_argument("--session", required=True, help="会话目录（可与 camera_recorder.py 共用）")
    parser.add_argument(
        "--match-column",
        choices=["host_timestamp_ns", "source_timestamp_ns"],
        default="host_timestamp_ns",
        help="雷达用于配准的时间列；设备时间需配合 clock_anchors.csv 使用",
    )
    args = parser.parse_args()
    try:
        summary = convert(Path(args.radar_log), Path(args.session), args.match_column)
    except (FileNotFoundError, ValueError) as error:
        sys.exit(f"[错误] {error}")
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
