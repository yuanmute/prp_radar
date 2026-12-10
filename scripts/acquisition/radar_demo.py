# 文件作用：通过 USB CANFD 适配器接收雷达报文，解析点云目标并保存原始 CSV。
# 日志写入 data/raw/radar_logs/<启动时间>_radar_log.csv。
#
# 数据链路：雷达 --CANFD--> USBCANFD 适配器 --USB--> 本脚本（DLL 调用）--> CSV
# 与 udp_receiver.py 的区别：后者经网络网关接收 UDP 包，本脚本直接走 USB。
#
# 重要函数：
# - run(duration_s, quiet, ...)：打开设备、采集指定时长、关闭设备并落盘，返回日志路径
#   （没有收到目标时不生成文件，返回 None）。
# - main()：命令行入口，--duration 指定采集时长，--quiet 关闭逐目标打印。
#
# 设备访问由 zlg_canfd.py 封装，报文解码由 sr75_protocol.py 完成（已按 SR75 协议 8.0
# 例帧测试，见 tests/test_sr75_protocol.py）。Ctrl+C 可提前结束，设备和文件都会正常关闭。

"""USB CANFD 雷达点云采集。"""

from __future__ import annotations

import argparse
import sys
from datetime import datetime
from pathlib import Path

if __package__:
    from .sr75_protocol import ClusterLogWriter, ClusterStreamDecoder, format_cluster
    from .zlg_canfd import CanfdChannel, CanfdError, capture
else:
    from sr75_protocol import ClusterLogWriter, ClusterStreamDecoder, format_cluster
    from zlg_canfd import CanfdChannel, CanfdError, capture

PROJECT_ROOT = Path(__file__).resolve().parents[2]
OUTPUT_DIR = PROJECT_ROOT / "data" / "raw" / "radar_logs"


def run(duration_s: float = 10.0, quiet: bool = False, output_dir: Path = OUTPUT_DIR,
        device_index: int = 0, channel_index: int = 0, dll=None) -> Path | None:
    """采集 duration_s 秒（0 表示直到 Ctrl+C），返回日志路径；没有数据时返回 None。"""
    # 启动时间作为文件名前缀，避免多次运行互相覆盖
    log_path = Path(output_dir) / f"{datetime.now():%Y%m%d_%H%M%S}_radar_log.csv"

    with ClusterLogWriter(log_path) as log:
        def on_cluster(cluster, meas_counter, sensor_id, device_timestamp_us):
            log.write_cluster(cluster, meas_counter=meas_counter, sensor_id=sensor_id,
                              device_timestamp_us=device_timestamp_us)
            if not quiet:
                print(format_cluster(cluster))

        decoder = ClusterStreamDecoder(on_cluster, verbose=not quiet)
        print("===== 初始化设备 =====")
        with CanfdChannel(dll, device_index, channel_index) as channel:
            print("开始接收雷达数据 (CANFD)，Ctrl+C 可提前结束...")
            try:
                frames = capture(channel, decoder.handle, duration_s)
                print(f"雷达数据接收结束，共 {frames} 帧")
            except KeyboardInterrupt:
                print("\n手动停止接收")
        if decoder.bad_frames:
            print(f"[警告] 共跳过 {decoder.bad_frames} 个无法解析的帧")
        print(log.summary())
        return log.path if log.rows else None


def main() -> None:
    parser = argparse.ArgumentParser(description="USB CANFD 雷达点云采集")
    parser.add_argument("--duration", type=float, default=10.0,
                        help="采集时长（秒），0 表示直到 Ctrl+C；同步会话建议 60~180")
    parser.add_argument("--quiet", action="store_true",
                        help="不逐目标打印（目标多时控制台输出会拖慢采集，正式录制建议开启）")
    parser.add_argument("--output-dir", type=Path, default=OUTPUT_DIR, help="日志输出目录")
    parser.add_argument("--device-index", type=int, default=0, help="适配器设备索引")
    parser.add_argument("--channel", type=int, default=0, help="适配器通道号（0 或 1）")
    args = parser.parse_args()
    if args.duration < 0:
        parser.error("--duration 不能为负数")

    try:
        run(args.duration, args.quiet, args.output_dir, args.device_index, args.channel)
    except CanfdError as error:
        sys.exit(f"[错误] {error}")


if __name__ == "__main__":
    main()
