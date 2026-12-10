# 文件作用：通过 USB CANFD 采集雷达数据，同时保留全量原始记录和经过
# 可信点筛选、历史安装偏航/平移补偿的记录。
# 原始 CSV 写入 data/raw/radar_logs/<启动时间>_raw.csv；
# 筛选结果写入 data/processed/radar_filter/<启动时间>_calib.csv。
#
# 重要类与函数：
# - FilterConfig：筛选窗口与安装补偿参数，默认值为历史场景参数，可用命令行覆盖。
# - apply_calib(dist_long, dist_lat, config)：先做平面偏航旋转，再叠加纵向、横向平移，
#   返回修正后的平面坐标 x_veh、y_veh。
# - is_reliable(dist_long, dist_lat, rcs, config)：按参考距离窗口、最低 RCS 和横向距离
#   上限判断目标是否满足筛选条件。
# - run(duration_s, config, ...)：采集并写两份 CSV，返回两个文件路径（无数据时为 None）。
# - main()：命令行入口。
#
# 设备访问由 zlg_canfd.py 封装，报文解码由 sr75_protocol.py 完成。
# 默认的参考距离、RCS 阈值、偏航和平移来自历史 10 m 场景，换场景必须重新给出；
# 这里的平面安装补偿不等同于相机与雷达的六自由度外参。

"""USB CANFD 雷达采集（含实时可信点筛选与平面安装补偿）。"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

if __package__:
    from .sr75_protocol import ClusterLogWriter, ClusterStreamDecoder, format_cluster
    from .zlg_canfd import CanfdChannel, CanfdError, capture
else:
    from sr75_protocol import ClusterLogWriter, ClusterStreamDecoder, format_cluster
    from zlg_canfd import CanfdChannel, CanfdError, capture

PROJECT_ROOT = Path(__file__).resolve().parents[2]
RAW_OUTPUT_DIR = PROJECT_ROOT / "data" / "raw" / "radar_logs"
CALIB_OUTPUT_DIR = PROJECT_ROOT / "data" / "processed" / "radar_filter"

CALIB_CSV_HEADER = [
    "timestamp", "cluster_id",
    "dist_long", "dist_lat", "radial_distance", "angle",
    "vrel_long", "height", "rcs", "dyn_prop", "target_class",
    "x_veh", "y_veh",          # 修正后的平面坐标
    "ref_dist", "rcs_min",     # 记录本次筛选参数，便于复查
]


@dataclass(frozen=True)
class FilterConfig:
    """筛选条件与安装补偿。默认值由 radar_calib_filter.py 分析历史 10 m 场景得出。"""

    ref_dist: float = 10.0    # 参考目标真实距离（m）
    long_tol: float = 2.0     # dist_long 允许偏差（m），窗口为 ref_dist ± long_tol
    rcs_min: float = 200.0    # RCS 阈值，低于此值视为不可信
    lat_max: float = 1.5      # |dist_lat| 最大值（m）
    yaw_deg: float = 1.908    # 偏航角偏差（°），正值表示雷达朝向偏左
    tx: float = -0.077        # 纵向平移补偿（m），= -(测距均值 - 真实距离)
    ty: float = -0.336        # 横向平移补偿（m），= -(dist_lat 均值)


DEFAULT_CONFIG = FilterConfig()


def apply_calib(dist_long: float, dist_lat: float,
                config: FilterConfig = DEFAULT_CONFIG) -> tuple[float, float]:
    """把雷达平面坐标修正到安装参考坐标：先偏航旋转，再加平移补偿。"""
    yaw = math.radians(config.yaw_deg)
    x_veh = math.cos(yaw) * dist_long - math.sin(yaw) * dist_lat + config.tx
    y_veh = math.sin(yaw) * dist_long + math.cos(yaw) * dist_lat + config.ty
    return x_veh, y_veh


def is_reliable(dist_long: float, dist_lat: float, rcs: float,
                config: FilterConfig = DEFAULT_CONFIG) -> bool:
    """可信点判断：距离窗口 + RCS + 横向限制。"""
    return (abs(dist_long - config.ref_dist) <= config.long_tol
            and rcs >= config.rcs_min
            and abs(dist_lat) <= config.lat_max)


def run(duration_s: float = 10.0, config: FilterConfig = DEFAULT_CONFIG, quiet: bool = False,
        raw_dir: Path = RAW_OUTPUT_DIR, calib_dir: Path = CALIB_OUTPUT_DIR,
        device_index: int = 0, channel_index: int = 0, dll=None) -> tuple[Path | None, Path | None]:
    """采集并写原始/筛选两份 CSV，返回 (原始路径, 筛选路径)；某份没有数据时为 None。"""
    prefix = f"{datetime.now():%Y%m%d_%H%M%S}"
    raw_log = ClusterLogWriter(Path(raw_dir) / f"{prefix}_raw.csv")
    calib_log = ClusterLogWriter(Path(calib_dir) / f"{prefix}_calib.csv", CALIB_CSV_HEADER)

    def on_cluster(cluster, meas_counter, sensor_id, device_timestamp_us):
        timestamp, _ = raw_log.write_cluster(
            cluster, meas_counter=meas_counter, sensor_id=sensor_id,
            device_timestamp_us=device_timestamp_us)
        reliable = is_reliable(cluster.dist_long, cluster.dist_lat, cluster.rcs, config)
        if reliable:
            x_veh, y_veh = apply_calib(cluster.dist_long, cluster.dist_lat, config)
            calib_log.write_row([
                timestamp, cluster.cluster_id,
                cluster.dist_long, cluster.dist_lat, cluster.radial_distance, cluster.angle,
                cluster.vrel_long, cluster.height, cluster.rcs, cluster.dyn_prop,
                cluster.cluster_class,
                round(x_veh, 4), round(y_veh, 4),
                config.ref_dist, config.rcs_min,
            ])
        if not quiet:
            print(f"{'[可信]' if reliable else '[杂波]'} {format_cluster(cluster)}")

    decoder = ClusterStreamDecoder(on_cluster, verbose=False)
    with raw_log, calib_log:
        print("===== 初始化设备 =====")
        with CanfdChannel(dll, device_index, channel_index) as channel:
            print(f"开始接收（参考距离 {config.ref_dist} m ± {config.long_tol} m，"
                  f"RCS≥{config.rcs_min}，偏航修正 {config.yaw_deg}°），Ctrl+C 可提前结束...")
            try:
                capture(channel, decoder.handle, duration_s)
                print("接收结束")
            except KeyboardInterrupt:
                print("\n手动停止接收")
    if decoder.bad_frames:
        print(f"[警告] 共跳过 {decoder.bad_frames} 个无法解析的帧")
    print(f"原始数据：{raw_log.summary()}")
    print(f"筛选数据：{calib_log.summary()}")
    return (raw_log.path if raw_log.rows else None,
            calib_log.path if calib_log.rows else None)


def main() -> None:
    d = DEFAULT_CONFIG
    parser = argparse.ArgumentParser(description="USB CANFD 雷达采集（含可信点筛选）")
    parser.add_argument("--duration", type=float, default=10.0, help="采集时长（秒），0 表示直到 Ctrl+C")
    parser.add_argument("--quiet", action="store_true", help="不逐目标打印")
    parser.add_argument("--ref-dist", type=float, default=d.ref_dist, help=f"参考目标真实距离 m（默认 {d.ref_dist}）")
    parser.add_argument("--long-tol", type=float, default=d.long_tol, help=f"纵向距离容差 m（默认 ±{d.long_tol}）")
    parser.add_argument("--rcs-min", type=float, default=d.rcs_min, help=f"RCS 最低阈值（默认 {d.rcs_min}）")
    parser.add_argument("--lat-max", type=float, default=d.lat_max, help=f"|dist_lat| 上限 m（默认 {d.lat_max}）")
    parser.add_argument("--yaw-deg", type=float, default=d.yaw_deg, help=f"偏航补偿 °（默认 {d.yaw_deg}）")
    parser.add_argument("--tx", type=float, default=d.tx, help=f"纵向平移补偿 m（默认 {d.tx}）")
    parser.add_argument("--ty", type=float, default=d.ty, help=f"横向平移补偿 m（默认 {d.ty}）")
    parser.add_argument("--device-index", type=int, default=0, help="适配器设备索引")
    parser.add_argument("--channel", type=int, default=0, help="适配器通道号（0 或 1）")
    args = parser.parse_args()
    if args.duration < 0:
        parser.error("--duration 不能为负数")

    config = FilterConfig(args.ref_dist, args.long_tol, args.rcs_min, args.lat_max,
                          args.yaw_deg, args.tx, args.ty)
    try:
        run(args.duration, config, args.quiet,
            device_index=args.device_index, channel_index=args.channel)
    except CanfdError as error:
        sys.exit(f"[错误] {error}")


if __name__ == "__main__":
    main()
