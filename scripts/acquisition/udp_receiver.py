# 文件作用：监听 UDP 端口（默认 4000），接收 ZQWL CANFD 网关转发的雷达报文，
# 解析点云目标并将原始记录保存到 data/raw/radar_logs/<启动时间>_radar_log.csv。
#
# 数据链路：雷达 --CANFD--> ZQWL 网关 --UDP--> 本脚本 --> CSV
#
# 重要函数：
# - iter_canfd_frames(packet)：检查网关包头、类型与长度，按每帧 80 字节拆分，
#   逐帧产出 GatewayFrame（网关时间、CAN ID、通道、是否错误帧、数据）。
#   格式不对时抛出 ValueError，不访问网络，可直接做单元测试。
# - run(port, duration_s, quiet, ...)：绑定端口、接收并解码、写 CSV，返回日志路径
#   （没有收到目标时不生成文件，返回 None）。
# - main()：命令行入口，--port、--duration、--quiet。
#
# CSV 同时保存主机接收时间与网关时间（device_timestamp_us）。
# 报文解码统一由 sr75_protocol.py 完成，与 USB 采集脚本共用。

"""ZQWL CANFD 网关 UDP 雷达点云采集。"""

from __future__ import annotations

import argparse
import socket
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Iterator, NamedTuple

if __package__:
    from .sr75_protocol import ClusterLogWriter, ClusterStreamDecoder, format_cluster
else:
    from sr75_protocol import ClusterLogWriter, ClusterStreamDecoder, format_cluster

PROJECT_ROOT = Path(__file__).resolve().parents[2]
OUTPUT_DIR = PROJECT_ROOT / "data" / "raw" / "radar_logs"

PACKET_HEAD = 0x55          # 网关包头标志
PACKET_TYPE_CANFD = 0x01    # 包类型：CANFD 数据
HEADER_SIZE = 6             # 包头 + 类型 + 2 字节保留 + 2 字节数据区长度
FRAME_SIZE = 80             # 网关中每个 CANFD 帧固定 80 字节
MAX_CANFD_DATA = 64


class GatewayFrame(NamedTuple):
    timestamp_us: int   # 网关时间戳（微秒）
    can_id: int
    channel: int        # CANFD 通道号（多通道网关时区分）
    is_error: bool
    is_fd: bool
    data: bytes


def iter_canfd_frames(packet: bytes) -> Iterator[GatewayFrame]:
    """拆分 ZQWL 网关的一个 UDP 包。

    包结构：
        [0]    包头标志 0x55
        [1]    包类型（0x01 = CANFD 数据）
        [2-3]  保留
        [4-5]  数据区长度（大端）
        [6:]   N × 80 字节 CANFD 帧 + 末尾 1 字节校验/结束
    帧结构（80 字节）：
        [0:8]    时间戳（微秒，大端 64 bit）
        [8:12]   CAN ID（大端 32 bit）
        [12:14]  标志位（bit7 错误帧，bit4 FD 帧）
        [14]     通道号
        [15]     数据长度（0~64）
        [16:]    数据
    """
    packet = bytes(packet)
    if len(packet) < HEADER_SIZE + 2:
        raise ValueError(f"网络包长度不足：{len(packet)} 字节")
    if packet[0] != PACKET_HEAD:
        raise ValueError(f"不是合法 ZQWL 包头：0x{packet[0]:02X}")
    if packet[1] != PACKET_TYPE_CANFD:
        raise ValueError(f"不支持的包类型：0x{packet[1]:02X}")
    data_len = int.from_bytes(packet[4:6], "big")
    if len(packet) < HEADER_SIZE + data_len + 1:
        raise ValueError(f"数据长度不匹配：包长 {len(packet)}，声明数据区 {data_len}")

    payload = packet[HEADER_SIZE:HEADER_SIZE + data_len]
    for start in range(0, len(payload) - FRAME_SIZE + 1, FRAME_SIZE):
        frame = payload[start:start + FRAME_SIZE]
        info = int.from_bytes(frame[12:14], "big")
        length = min(frame[15], MAX_CANFD_DATA)
        yield GatewayFrame(
            timestamp_us=int.from_bytes(frame[0:8], "big"),
            can_id=int.from_bytes(frame[8:12], "big"),
            channel=frame[14],
            is_error=bool((info >> 7) & 0x01),
            is_fd=bool((info >> 4) & 0x01),
            data=frame[16:16 + length],
        )


def run(port: int = 4000, duration_s: float = 0.0, quiet: bool = False,
        output_dir: Path = OUTPUT_DIR, bind_ip: str = "0.0.0.0") -> Path | None:
    """接收 duration_s 秒（0 表示直到 Ctrl+C），返回日志路径；没有数据时返回 None。"""
    log_path = Path(output_dir) / f"{datetime.now():%Y%m%d_%H%M%S}_radar_log.csv"
    bad_packets = 0
    error_frames = 0

    with ClusterLogWriter(log_path) as log, \
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        def on_cluster(cluster, meas_counter, sensor_id, device_timestamp_us):
            log.write_cluster(cluster, meas_counter=meas_counter, sensor_id=sensor_id,
                              device_timestamp_us=device_timestamp_us)
            if not quiet:
                print(format_cluster(cluster))

        decoder = ClusterStreamDecoder(on_cluster, verbose=not quiet)
        try:
            sock.bind((bind_ip, port))
        except OSError as error:
            raise OSError(f"无法监听 UDP 端口 {port}（可能被其他程序占用）：{error}") from error
        # 定期醒来检查时长，也让 Windows 上的 Ctrl+C 能及时生效
        sock.settimeout(0.5)
        print(f"正在监听 UDP 端口 {port}，Ctrl+C 停止...")

        start = time.monotonic()
        try:
            while not duration_s or time.monotonic() - start < duration_s:
                try:
                    # 缓冲区取 UDP 最大包长，避免一个网关包含多帧时被截断
                    packet, _ = sock.recvfrom(65535)
                except socket.timeout:
                    continue
                try:
                    for frame in iter_canfd_frames(packet):
                        if frame.is_error:
                            error_frames += 1
                            continue
                        decoder.handle(frame.can_id, frame.data, frame.timestamp_us)
                except ValueError as error:
                    bad_packets += 1
                    if bad_packets <= 5:
                        print(f"[警告] 跳过网络包：{error}")
        except KeyboardInterrupt:
            print("\n手动停止接收")

        if bad_packets or error_frames or decoder.bad_frames:
            print(f"[警告] 跳过 {bad_packets} 个格式不符的网络包、{error_frames} 个 CAN 错误帧、"
                  f"{decoder.bad_frames} 个无法解析的帧")
        print(log.summary())
        return log.path if log.rows else None


def main() -> None:
    parser = argparse.ArgumentParser(description="ZQWL 网关 UDP 雷达点云采集")
    parser.add_argument("--port", type=int, default=4000, help="监听端口，需与网关配置的目标端口一致")
    parser.add_argument("--duration", type=float, default=0.0, help="采集时长（秒），0 表示直到 Ctrl+C")
    parser.add_argument("--quiet", action="store_true",
                        help="不逐目标打印（目标多时控制台输出会拖慢采集，正式录制建议开启）")
    parser.add_argument("--output-dir", type=Path, default=OUTPUT_DIR, help="日志输出目录")
    args = parser.parse_args()
    if args.duration < 0:
        parser.error("--duration 不能为负数")

    try:
        run(args.port, args.duration, args.quiet, args.output_dir)
    except OSError as error:
        sys.exit(f"[错误] {error}")


if __name__ == "__main__":
    main()
