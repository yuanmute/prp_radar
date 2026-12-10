# 文件作用：离线筛选雷达 CSV 中近前方、强反射且距离集中的可信目标，
# 输出筛选统计和安装补偿建议，保存用于后续检查的处理 CSV。
# 它分析雷达历史数据，不求解相机与雷达的外参。
#
# 重要函数：
# - load_csv(path)：读取 CSV 并去掉字段名和值周围的空白，兼容历史对齐表头。
# - fv(row, key)：把指定字段转换为浮点数，供筛选和统计计算使用。
# - detect_peak_distance(rows, bin_size, min_count)：按纵向距离分箱，以平均 RCS、
#   目标数量和 RCS 稳定性综合评分，返回主反射距离及每箱分数。
# - filter_calib_points(...)：先按角度和 RCS 初筛，再确定或指定参考距离，
#   最后按距离窗口保留目标，返回筛选结果、实际参考距离和评分。
# - compute_stats(values)：计算数量、均值、总体标准差、最小值与最大值。
# - print_report(...)：打印筛选比例、参数、距离/横向/角度等统计和安装建议。
# - write_filtered_csv(rows, out_path, fieldnames)：按原字段顺序保存筛选后的 CSV。
# - main()：读取命令行参数，执行筛选与报告输出；有结果时保存处理文件。
#
# 默认结果写入 data/processed/radar_filter/；--output 可指定输出文件。

"""
radar_calib_filter.py
对 radar_demo.py 输出的 CSV 进行可信数据过滤，生成配准专用 CSV 并给出安装偏差建议。

筛选策略（无需预设参考距离）：
  1. 角度过滤   ：|angle| <= ANGLE_MAX，仅保留近正前方的点
  2. RCS 阈值   ：rcs >= RCS_MIN，仅保留强反射点
  3. 自动峰值检测：对剩余点按 dist_long 分箱，以 mean_rcs × √n / (1+std_rcs)
                  综合评分，自动定位主要反射目标所在距离
  4. 距离收敛   ：保留峰值距离 ± LONG_TOL 内的点

用法：
    python radar_calib_filter.py <input_csv> [--rcs-min 170] [--angle-max 10] [--long-tol 1.5]

示例：
    python radar_calib_filter.py 20260525_203442_radar_log.csv
    python radar_calib_filter.py 20260525_203442_radar_log.csv --rcs-min 150 --angle-max 15
"""

import csv
import math
import sys
import argparse
import statistics
import collections
from pathlib import Path


# ── 默认过滤参数 ────────────────────────────────────────────────────────────
DEFAULT_RCS_MIN   = 170    # RCS 阈值，低于此值视为不可信
DEFAULT_ANGLE_MAX = 10.0   # |angle| 上限（°），仅保留近正前方的点
DEFAULT_LONG_TOL  = 1.5    # 峰值距离 ± 容差（m）
DEFAULT_BIN_SIZE  = 1.0    # 直方图分箱宽度（m）
DEFAULT_MIN_COUNT = 30     # 候选距离 bin 最少点数（过少说明不稳定或为孤立杂波）
# ──────────────────────────────────────────────────────────────────────────


def load_csv(path: Path) -> list[dict]:
    with open(path, newline='', encoding='utf-8') as f:
        reader = csv.DictReader(f)
        # 字段名和值都去掉多余空白（CSV 有时含对齐空格）
        rows = []
        for row in reader:
            rows.append({k.strip(): v.strip() for k, v in row.items()})
        return rows


def fv(row: dict, key: str) -> float:
    return float(row[key])


def detect_peak_distance(rows: list[dict], bin_size: float,
                         min_count: int) -> tuple[float, dict]:
    """在已初步过滤的点中，用综合评分自动找主要反射目标的距离。

    评分 = mean_rcs × sqrt(n) / (1 + std_rcs)
    - mean_rcs 高：反射强
    - sqrt(n) 大：出现频率高（目标稳定存在）
    - std_rcs 小：帧间反射强度稳定
    只有点数 >= min_count 的 bin 才参与评分，排除孤立杂波。

    返回：(峰值距离, {bin_center: score, ...} 供调试)
    """
    bins: dict[float, list[float]] = collections.defaultdict(list)
    for r in rows:
        center = round(fv(r, 'dist_long') / bin_size) * bin_size
        bins[center].append(fv(r, 'rcs'))

    scores = {}
    for center, rcs_list in bins.items():
        n = len(rcs_list)
        if n < min_count:
            continue
        mean_r = sum(rcs_list) / n
        std_r  = statistics.pstdev(rcs_list) if n > 1 else 0.0
        scores[center] = mean_r * math.sqrt(n) / (1.0 + std_r)

    if not scores:
        return float('nan'), {}

    best = max(scores, key=lambda k: scores[k])
    return best, scores


def filter_calib_points(rows: list[dict], rcs_min: float, angle_max: float,
                        long_tol: float, bin_size: float, min_count: int,
                        ref_dist: float | None) -> tuple[list[dict], float, dict]:
    """三步过滤：角度 + RCS → 距离定位 → 距离收敛

    ref_dist 不为 None 时跳过自动检测，直接用该距离作为基准。
    返回：(过滤后点列表, 实际使用的峰值距离, 各bin得分字典)
    """
    # 步骤 1：角度 + RCS 初筛
    candidates = [
        r for r in rows
        if abs(fv(r, 'angle')) <= angle_max and fv(r, 'rcs') >= rcs_min
    ]

    if not candidates:
        return [], float('nan'), {}

    # 步骤 2：确定基准距离
    if ref_dist is not None:
        peak_dist = ref_dist
        scores = {}
    else:
        peak_dist, scores = detect_peak_distance(candidates, bin_size, min_count)

    if math.isnan(peak_dist):
        return [], float('nan'), scores

    # 步骤 3：收敛到基准距离附近
    result = [
        r for r in candidates
        if abs(fv(r, 'dist_long') - peak_dist) <= long_tol
    ]

    return result, peak_dist, scores


def compute_stats(values: list[float]) -> dict:
    n = len(values)
    if n == 0:
        return {'n': 0, 'mean': None, 'std': None, 'min': None, 'max': None}
    mean = statistics.mean(values)
    std  = statistics.pstdev(values) if n > 1 else 0.0
    return {'n': n, 'mean': mean, 'std': std, 'min': min(values), 'max': max(values)}


def print_report(total: int, filtered: list[dict], peak_dist: float,
                 scores: dict, rcs_min: float, angle_max: float, long_tol: float):
    n = len(filtered)
    print("=" * 60)
    print("  雷达配准过滤报告")
    print("=" * 60)
    print(f"  原始总点数       : {total}")
    print(f"  过滤后点数       : {n}  ({n/total*100:.1f}%)")
    print(f"  过滤条件         :")
    print(f"    rcs            : >= {rcs_min}")
    print(f"    |angle|        : <= {angle_max}°")
    print(f"    自动检测距离   : {peak_dist:.1f} m  ± {long_tol} m")
    print()

    # 打印评分前5的候选距离
    top5 = sorted(scores.items(), key=lambda x: -x[1])[:5]
    print("── 候选目标距离（评分前5）─────────────────────────────")
    for dist, score in top5:
        marker = " ← 选中" if abs(dist - peak_dist) < 0.01 else ""
        print(f"  {dist:6.1f} m  score={score:8.1f}{marker}")
    print()

    if n == 0:
        print("  [警告] 过滤后无有效点，请放宽 --rcs-min 或 --angle-max。")
        return

    long_vals  = [fv(r, 'dist_long') for r in filtered]
    lat_vals   = [fv(r, 'dist_lat')  for r in filtered]
    angle_vals = [fv(r, 'angle')     for r in filtered]
    rcs_vals   = [fv(r, 'rcs')       for r in filtered]

    sl   = compute_stats(long_vals)
    sa   = compute_stats(angle_vals)
    slat = compute_stats(lat_vals)

    angle_bias = sa['mean']
    lat_bias   = slat['mean']

    print("── 各字段统计 ──────────────────────────────────────────")
    for name, s in [('dist_long (m)', sl), ('dist_lat  (m)', slat),
                    ('angle     (°)', sa), ('rcs   (dBsm)', compute_stats(rcs_vals))]:
        print(f"  {name:18s}: mean={s['mean']:7.3f}  std={s['std']:6.3f}"
              f"  min={s['min']:7.3f}  max={s['max']:7.3f}  n={s['n']}")

    print()
    print("── 配准建议（需提供真实距离才能计算纵向偏差）─────────")
    print(f"  自动检测目标距离 : {sl['mean']:.3f} m（测量均值）")
    print(f"  若已知真实距离   : Δlong = 测量均值 - 真实距离")
    print()
    print(f"  横向均值(dist_lat): {slat['mean']:+.3f} m  "
          f"({'偏左' if slat['mean'] > 0 else '偏右'}，外参 T_y 补偿)")
    print()
    print(f"  方位角均值(angle) : {angle_bias:+.3f}°  "
          f"({'偏左' if angle_bias > 0 else '偏右'}，外参 R_yaw 补偿)")
    print(f"  角度标准差        : {sa['std']:.3f}°  "
          f"({'稳定' if sa['std'] < 1.0 else '抖动偏大，建议增加采样时间'})")
    print()
    yaw_rad = math.radians(angle_bias)
    print("── 已知偏航角的修正公式 ────────────────────────────────")
    print(f"  x_veh = cos({angle_bias:.3f}°)·x_radar - sin({angle_bias:.3f}°)·y_radar + ΔT_x")
    print(f"  y_veh = sin({angle_bias:.3f}°)·x_radar + cos({angle_bias:.3f}°)·y_radar + ({-lat_bias:+.3f})")
    print("=" * 60)


def write_filtered_csv(rows: list[dict], out_path: Path, fieldnames: list[str]):
    with open(out_path, 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    print(f"\n  已保存过滤后数据 → {out_path}")


def main():
    parser = argparse.ArgumentParser(description='雷达 CSV 可信数据过滤与配准建议（自动检测目标距离）')
    parser.add_argument('input_csv', help='radar_demo.py 输出的 CSV 文件路径')
    parser.add_argument('--rcs-min',   type=float, default=DEFAULT_RCS_MIN,
                        help=f'RCS 最低阈值（默认 {DEFAULT_RCS_MIN}）')
    parser.add_argument('--angle-max', type=float, default=DEFAULT_ANGLE_MAX,
                        help=f'|angle| 上限（°，默认 {DEFAULT_ANGLE_MAX}）')
    parser.add_argument('--long-tol',  type=float, default=DEFAULT_LONG_TOL,
                        help=f'峰值距离容差 m（默认 ±{DEFAULT_LONG_TOL}）')
    parser.add_argument('--bin-size',  type=float, default=DEFAULT_BIN_SIZE,
                        help=f'直方图分箱宽度 m（默认 {DEFAULT_BIN_SIZE}）')
    parser.add_argument('--min-count', type=int,   default=DEFAULT_MIN_COUNT,
                        help=f'候选 bin 最少点数（默认 {DEFAULT_MIN_COUNT}）')
    parser.add_argument('--output', type=Path, default=None,
                        help='输出 CSV；默认写入 data/processed/radar_filter')
    parser.add_argument('--ref-dist',  type=float, default=None,
                        help='已知参考距离 m（提供时跳过自动检测，直接用此值）')
    args = parser.parse_args()

    in_path = Path(args.input_csv)
    if not in_path.exists():
        print(f"[错误] 找不到文件：{in_path}")
        sys.exit(1)

    rows = load_csv(in_path)
    if not rows:
        print("[错误] CSV 为空")
        sys.exit(1)

    fieldnames = [k.strip() for k in rows[0].keys()]

    filtered, peak_dist, scores = filter_calib_points(
        rows, args.rcs_min, args.angle_max, args.long_tol,
        args.bin_size, args.min_count, args.ref_dist
    )

    print_report(len(rows), filtered, peak_dist, scores,
                 args.rcs_min, args.angle_max, args.long_tol)

    if filtered:
        stem     = in_path.stem
        project_root = Path(__file__).resolve().parents[2]
        out_path = args.output or project_root / 'data' / 'processed' / 'radar_filter' / f"{stem}_calib.csv"
        out_path.parent.mkdir(parents=True, exist_ok=True)
        write_filtered_csv(filtered, out_path, fieldnames)


if __name__ == '__main__':
    main()
