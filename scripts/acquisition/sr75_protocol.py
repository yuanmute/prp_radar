# 文件作用：SR75 毫米波雷达 CAN/CANFD 报文的统一解析模块，供 USB（radar_demo.py、
# radar_demo_calib.py）和 UDP（udp_receiver.py）两条采集链路共用。
# 纯 Python 标准库实现，不访问硬件，可直接用协议例帧做单元测试。
#
# 依据：docs/hardware/SR75雷达通信协议_8.0(1).pdf
#   - 1.3 节 0x201 雷达配置返回（输出模式、雷达 ID）
#   - 1.3 节 帧 ID = 基础 ID + SensorID * 0x10（雷达 ID 0~7）
#   - 2.2/2.3 节 点云模式（Cluster）0x600 状态、0x701 数据
#   - 2.4/2.5 节 轨迹模式（Object）0x600 状态、0x701 两帧组成一个目标
#   - 第 2 章开头：CANFD 下 5/7 个目标会用 0xCC 补齐到 6/8 个目标长度
#
# 信号表的 Start 为 Motorola（大端）格式下最低有效位的位置，
# 例如 Cluster_DistLong(Start 19, Len 13) = data[1] 全部 + data[2] 高 5 位。
#
# 重要函数：
# - split_message_id(can_id)：拆出基础报文 ID 与雷达 ID。
# - decode_radar_state(data)：解析 0x201，得到当前输出模式（点云/轨迹）。
# - decode_cluster_status / decode_cluster：点云模式 0x600 / 0x701。
# - decode_object_status / decode_object_frame0 / decode_object_frame1：轨迹模式。
# - ObjectAssembler：把轨迹模式的 Frame0、Frame1 按目标 ID 拼成完整目标。
# - iter_target_slots(payload)：按 8 字节拆分 0x701 负载并跳过 0xCC 补齐槽。
# - host_now()：同一时刻的主机时间文本与 Unix 纳秒，供 CSV 两个时间列使用。
# - cluster_csv_row(...)：生成与历史日志兼容的 CSV 行（新增列追加在末尾）。
# - ClusterLogWriter：点云 CSV 日志，收到第一个目标时才创建文件。
# - ClusterStreamDecoder：按 CAN ID 分发报文，供各采集脚本共用。

from __future__ import annotations

import csv
import math
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterator, Optional

# ---------------------------------------------------------------------------
# 报文 ID
# ---------------------------------------------------------------------------
MSG_RADAR_STATE = 0x201
MSG_VERSION = 0x700
MSG_STATUS = 0x600     # 点云状态 / 轨迹状态（含义取决于输出模式）
MSG_DATA = 0x701       # 点云数据 / 轨迹数据（含义取决于输出模式）

_KNOWN_BASE_IDS = (MSG_RADAR_STATE, MSG_VERSION, MSG_STATUS, MSG_DATA)

OUTPUT_TYPE_NONE = 0
OUTPUT_TYPE_OBJECT = 1
OUTPUT_TYPE_CLUSTER = 2
OUTPUT_TYPE_NAMES = {0: "none", 1: "object", 2: "cluster", 3: "reserved"}

PAD_BYTE = 0xCC
SLOT_SIZE = 8


def split_message_id(can_id: int) -> tuple[int, Optional[int]]:
    """把 CAN ID 拆成 (基础 ID, 雷达 ID)。

    协议规定 MsgID = MsgID_0 + SensorID * 0x10，SensorID 为 0~7。
    不属于已知报文时返回 (can_id, None)。
    """
    for base in _KNOWN_BASE_IDS:
        offset = can_id - base
        if 0 <= offset <= 0x70 and offset % 0x10 == 0:
            return base, offset // 0x10
    return can_id, None


def _require(data, length: int = 8) -> bytes:
    data = bytes(data)
    if len(data) < length:
        raise ValueError(f"报文长度不足 {length} 字节：{len(data)}")
    return data


def _round(value: float, ndigits: int = 4) -> float:
    # 消除 raw*0.05-100 这类换算产生的浮点尾差（如 26.000000000000004）
    return round(value, ndigits)


def polar_from_xy(dist_long: float, dist_lat: float) -> tuple[float, float]:
    """由纵向/横向距离计算径向距离与方位角（度，atan(lat/long)，左正右负取决于雷达坐标定义）。"""
    radial = math.hypot(dist_long, dist_lat)
    angle = math.degrees(math.atan2(dist_lat, dist_long))
    return _round(radial), _round(angle)


def iter_target_slots(payload) -> Iterator[bytes]:
    """把 0x701 负载按 8 字节拆分为目标槽，跳过 0xCC 补齐槽和不足 8 字节的尾部。"""
    payload = bytes(payload)
    for start in range(0, len(payload) - SLOT_SIZE + 1, SLOT_SIZE):
        slot = payload[start:start + SLOT_SIZE]
        if all(b == PAD_BYTE for b in slot):
            continue
        yield slot


# ---------------------------------------------------------------------------
# 0x201 雷达配置返回
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class RadarState:
    sensor_id: int
    output_type: int
    canfd_frame: bool

    @property
    def output_type_name(self) -> str:
        return OUTPUT_TYPE_NAMES.get(self.output_type, "unknown")


def decode_radar_state(data) -> RadarState:
    d = _require(data)
    return RadarState(
        sensor_id=d[4] & 0x07,                 # Start 32, Len 3
        output_type=(d[5] >> 2) & 0x03,        # Start 42, Len 2
        canfd_frame=bool((d[6] >> 1) & 0x01),  # Start 49, Len 1
    )


# ---------------------------------------------------------------------------
# 点云模式（Cluster）
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class ClusterStatus:
    nof_objects: int
    meas_counter: int
    interface_version: int
    subframe_number: int


def decode_cluster_status(data) -> ClusterStatus:
    d = _require(data)
    return ClusterStatus(
        nof_objects=(d[0] << 8) | d[1],        # Start 8, Len 16
        meas_counter=(d[2] << 8) | d[3],       # Start 24, Len 16
        interface_version=d[4],                # Start 32, Len 8
        subframe_number=d[5],                  # Start 40, Len 8
    )


@dataclass(frozen=True)
class Cluster:
    cluster_id: int
    dist_long: float     # m，纵向（前向）
    dist_lat: float      # m，横向
    vrel_long: float     # m/s，径向速度
    dyn_prop: int
    cluster_class: int   # 协议标注“暂未使用”
    height: float        # m
    rcs: int             # 协议原始值，单位 dB（信噪比）
    radial_distance: float
    angle: float         # 度


def decode_cluster(data) -> Cluster:
    """解析点云模式 0x701 中的一个 8 字节目标。"""
    d = _require(data)
    dist_long_raw = (d[1] << 5) | (d[2] >> 3)            # Start 19, Len 13
    dist_lat_raw = ((d[2] & 0x07) << 8) | d[3]           # Start 24, Len 11
    vrel_raw = (d[4] << 2) | (d[5] >> 6)                 # Start 46, Len 10
    dyn_prop = d[6] & 0x07                               # Start 48, Len 3
    cluster_class = (d[6] >> 3) & 0x03                   # Start 51, Len 2
    height_raw = ((d[5] & 0x3F) << 3) | (d[6] >> 5)      # Start 53, Len 9

    dist_long = _round(dist_long_raw * 0.05 - 100)
    dist_lat = _round(dist_lat_raw * 0.05 - 50)
    radial, angle = polar_from_xy(dist_long, dist_lat)
    return Cluster(
        cluster_id=d[0],
        dist_long=dist_long,
        dist_lat=dist_lat,
        vrel_long=_round(vrel_raw * 0.05 - 16),
        dyn_prop=dyn_prop,
        cluster_class=cluster_class,
        height=_round(height_raw * 0.25 - 64),
        rcs=d[7],
        radial_distance=radial,
        angle=angle,
    )


# ---------------------------------------------------------------------------
# 轨迹模式（Object）
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class ObjectStatus:
    nof_objects: int
    meas_counter: int
    car_speed: float     # m/s


def decode_object_status(data) -> ObjectStatus:
    d = _require(data)
    return ObjectStatus(
        nof_objects=d[0],                              # Start 0, Len 8
        meas_counter=(d[1] << 8) | d[2],               # Start 16, Len 16
        car_speed=_round(((d[3] << 8) | d[4]) * 0.1 - 20),  # Start 32, Len 16
    )


def object_frame_index(data) -> int:
    """轨迹模式 0x701 槽的帧号：0 = Frame0（位置/速度），1 = Frame1（高度统计）。"""
    return (bytes(data)[0] >> 7) & 0x01


@dataclass(frozen=True)
class ObjectFrame0:
    object_id: int
    dist_y: float        # m，纵向
    dist_x: float        # m，横向
    vrel_y: float        # m/s，纵向速度
    vrel_x: float        # m/s，横向速度
    dyn_prop: int
    object_class: int
    rcs: int


def decode_object_frame0(data) -> ObjectFrame0:
    d = _require(data)
    if object_frame_index(d) != 0:
        raise ValueError("不是 Frame0（data[0] 最高位应为 0）")
    return ObjectFrame0(
        object_id=d[0] & 0x7F,
        dist_y=_round((((d[1] << 5) | (d[2] >> 3)) * 0.05) - 100),
        dist_x=_round(((((d[2] & 0x07) << 8) | d[3]) * 0.05) - 50),
        vrel_y=_round((((d[4] << 2) | (d[5] >> 6)) * 0.25) - 128),
        vrel_x=_round(((((d[5] & 0x3F) << 3) | (d[6] >> 5)) * 0.25) - 64),
        dyn_prop=d[6] & 0x07,
        object_class=(d[6] >> 3) & 0x03,
        rcs=d[7],
    )


@dataclass(frozen=True)
class ObjectFrame1:
    object_id: int
    dist_z: float
    rz_mean: float
    rz_std: float
    rz_counts: tuple[int, int, int, int, int]
    confidence: int


def decode_object_frame1(data) -> ObjectFrame1:
    d = _require(data)
    if object_frame_index(d) != 1:
        raise ValueError("不是 Frame1（data[0] 最高位应为 1）")
    return ObjectFrame1(
        object_id=d[0] & 0x7F,
        dist_z=_round(((d[1] << 2) | (d[2] >> 6)) * 0.1 - 30),          # Start 22, Len 10
        rz_mean=_round((((d[2] & 0x3F) << 4) | (d[3] >> 4)) * 0.1 - 30),  # Start 28, Len 10
        rz_std=_round((((d[3] & 0x0F) << 6) | (d[4] >> 2)) * 0.1 - 30),   # Start 34, Len 10
        rz_counts=(
            ((d[4] & 0x03) << 2) | (d[5] >> 6),   # (-0.5, 0.5) m
            (d[5] >> 2) & 0x0F,                   # (+0.5, +1) m
            ((d[5] & 0x03) << 2) | (d[6] >> 6),   # (-1.0, -0.5) m
            (d[6] >> 2) & 0x0F,                   # (+1.0, +30) m
            ((d[6] & 0x03) << 2) | (d[7] >> 6),   # (-30, -1.0) m
        ),
        confidence=d[7] & 0x3F,                   # Start 56, Len 6
    )


@dataclass
class ObjectTrack:
    frame0: ObjectFrame0
    frame1: Optional[ObjectFrame1] = None

    @property
    def object_id(self) -> int:
        return self.frame0.object_id


@dataclass
class ObjectAssembler:
    """把轨迹模式下的 Frame0/Frame1 按目标 ID 拼接成完整目标。

    用法：每收到一个 0x600 先调用 start_cycle()，再把 0x701 的每个槽交给 feed()；
    下一次 start_cycle() 或 flush() 返回上一周期的目标列表。
    """
    _pending: dict = field(default_factory=dict)

    def start_cycle(self) -> list[ObjectTrack]:
        return self.flush()

    def feed(self, slot) -> None:
        if object_frame_index(slot) == 0:
            f0 = decode_object_frame0(slot)
            self._pending[f0.object_id] = ObjectTrack(frame0=f0)
        else:
            f1 = decode_object_frame1(slot)
            track = self._pending.get(f1.object_id)
            if track is not None:
                track.frame1 = f1

    def flush(self) -> list[ObjectTrack]:
        tracks = list(self._pending.values())
        self._pending = {}
        return tracks


# ---------------------------------------------------------------------------
# CSV 输出（点云模式）
# ---------------------------------------------------------------------------
# 前 11 列与历史日志一致，calibration/utils.py 等按列名读取；新增列追加在末尾。
# host_timestamp_ns 为主机 Unix 纳秒时间，与 timestamp 文本同一时刻，供会话转换精确对齐。
CLUSTER_CSV_HEADER = [
    "timestamp", "cluster_id", "dist_long", "dist_lat", "radial_distance",
    "angle", "vrel_long", "height", "rcs", "dyn_prop", "target_class",
    "meas_counter", "sensor_id", "device_timestamp_us", "decoder_version",
    "host_timestamp_ns",
]

DECODER_VERSION = "sr75_v8_cluster_1"


def host_now() -> tuple[str, int]:
    """返回同一时刻的主机时间文本（本地时间，毫秒）与 Unix 纳秒整数。"""
    ns = time.time_ns()
    text = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(ns // 1_000_000_000))
    return f"{text}.{(ns // 1_000_000) % 1000:03d}", ns


def cluster_csv_row(host_timestamp: str, cluster: Cluster, *,
                    meas_counter: Optional[int] = None,
                    sensor_id: Optional[int] = None,
                    device_timestamp_us: Optional[int] = None,
                    host_timestamp_ns: Optional[int] = None) -> list:
    return [
        host_timestamp, cluster.cluster_id, cluster.dist_long, cluster.dist_lat,
        cluster.radial_distance, cluster.angle, cluster.vrel_long, cluster.height,
        cluster.rcs, cluster.dyn_prop, cluster.cluster_class,
        "" if meas_counter is None else meas_counter,
        "" if sensor_id is None else sensor_id,
        "" if device_timestamp_us is None else device_timestamp_us,
        DECODER_VERSION,
        "" if host_timestamp_ns is None else host_timestamp_ns,
    ]


class ClusterLogWriter:
    """点云 CSV 日志。收到第一个目标时才创建文件，设备没接通时不会留下空日志。

    可作上下文管理器使用；rows 为已写入的目标数，没有数据时 path 对应的文件不存在。
    """

    def __init__(self, path, header=None):
        self.path = Path(path)
        self.header = list(header or CLUSTER_CSV_HEADER)
        self.rows = 0
        self._file = None
        self._writer = None

    def write_row(self, row) -> None:
        if self._writer is None:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self._file = self.path.open("w", encoding="utf-8", newline="")
            self._writer = csv.writer(self._file)
            self._writer.writerow(self.header)
        self._writer.writerow(row)
        self.rows += 1

    def write_cluster(self, cluster: Cluster, *, meas_counter=None, sensor_id=None,
                      device_timestamp_us=None) -> tuple[str, int]:
        """按 CLUSTER_CSV_HEADER 写入一个目标，返回本行使用的 (时间文本, Unix 纳秒)。"""
        text, ns = host_now()
        self.write_row(cluster_csv_row(
            text, cluster, meas_counter=meas_counter, sensor_id=sensor_id,
            device_timestamp_us=device_timestamp_us, host_timestamp_ns=ns,
        ))
        return text, ns

    def close(self) -> None:
        if self._file is not None:
            self._file.close()
            self._file = None
            self._writer = None

    def __enter__(self) -> "ClusterLogWriter":
        return self

    def __exit__(self, *exc_info) -> None:
        self.close()

    def summary(self) -> str:
        if self.rows:
            return f"已保存 {self.rows} 条目标记录：{self.path}"
        return f"没有收到目标数据，未生成 {self.path.name}"


def format_cluster(cluster: Cluster) -> str:
    return (f"[点云目标] ID:{cluster.cluster_id:3d}  long={cluster.dist_long:7.2f}m  "
            f"lat={cluster.dist_lat:6.2f}m  R={cluster.radial_distance:6.2f}m  "
            f"angle={cluster.angle:6.2f}°  v={cluster.vrel_long:6.2f}m/s  "
            f"h={cluster.height:6.2f}m  rcs={cluster.rcs:3d}  dyn={cluster.dyn_prop}")


# ---------------------------------------------------------------------------
# 采集链路共用的报文分发器
# ---------------------------------------------------------------------------
class ClusterStreamDecoder:
    """点云模式下的报文分发：记录周期计数，跳过补齐槽，检测输出模式不一致。

    on_cluster(cluster, meas_counter, sensor_id, device_timestamp_us) 对每个有效目标调用一次。
    若 0x201 报告雷达处于轨迹模式，后续 0x600/0x701 不按点云解析并给出警告，
    避免把轨迹帧写成错误的点云数据。
    """

    def __init__(self, on_cluster, log=print, verbose: bool = True):
        self.on_cluster = on_cluster
        self.log = log
        self.verbose = verbose
        self.meas_counter: Optional[int] = None
        self.radar_state: Optional[RadarState] = None
        self.bad_frames = 0
        self._mode_warned = False

    @property
    def mode_mismatch(self) -> bool:
        return (self.radar_state is not None
                and self.radar_state.output_type != OUTPUT_TYPE_CLUSTER)

    def handle(self, can_id: int, payload, device_timestamp_us: Optional[int] = None) -> None:
        """处理一帧报文。长度不足的帧只计数并跳过，不让一帧坏数据中断整段采集。"""
        try:
            self._dispatch(can_id, bytes(payload), device_timestamp_us)
        except ValueError as error:
            self.bad_frames += 1
            if self.bad_frames <= 5:
                self.log(f"[警告] 跳过无法解析的帧 ID=0x{can_id:X}：{error}")

    def _dispatch(self, can_id: int, payload: bytes, device_timestamp_us: Optional[int]) -> None:
        base, sensor_id = split_message_id(can_id)
        if base == MSG_RADAR_STATE:
            self.radar_state = decode_radar_state(payload)
            self.log(f"[雷达状态] 雷达ID={self.radar_state.sensor_id} "
                     f"输出模式={self.radar_state.output_type_name} "
                     f"CANFD={'FD' if self.radar_state.canfd_frame else 'Classic'}")
            return
        if base in (MSG_STATUS, MSG_DATA) and self.mode_mismatch:
            if not self._mode_warned:
                self.log(f"[警告] 雷达输出模式为 {self.radar_state.output_type_name}，"
                         "本采集脚本只记录点云模式；请把雷达配置为 Cluster 输出。"
                         "轨迹模式解析见 sr75_protocol.ObjectAssembler。")
                self._mode_warned = True
            return
        if base == MSG_STATUS:
            status = decode_cluster_status(payload)
            self.meas_counter = status.meas_counter
            if self.verbose:
                self.log(f"[点云状态] 目标数={status.nof_objects} 循环计数={status.meas_counter} "
                         f"接口版本={status.interface_version} 子帧={status.subframe_number}")
        elif base == MSG_DATA:
            for slot in iter_target_slots(payload):
                cluster = decode_cluster(slot)
                self.on_cluster(cluster, self.meas_counter, sensor_id, device_timestamp_us)
        elif self.verbose:
            hex_data = " ".join(f"{b:02X}" for b in payload)
            self.log(f"[其他帧] ID=0x{can_id:X} LEN={len(payload)} Data=({hex_data})")
