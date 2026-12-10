# 文件作用：封装 USB CANFD 适配器（ControlCANFD.dll）的结构体、初始化与接收，
# 供 radar_demo.py 和 radar_demo_calib.py 共用，避免两份脚本各自维护一套 DLL 代码。
#
# 重要结构：ZCAN_CANFD_FRAME 表示 CANFD 帧；ZCAN_ReceiveFD_Data 为帧加设备时间；
# ZCAN_CHANNEL_INIT_CONFIG 封装通道初始化参数。字段顺序和位宽与 DLL 的 C 结构体一致。
#
# 重要类与函数：
# - load_dll(path)：加载 vendor/canfd/ControlCANFD.dll 并声明各函数的参数/返回类型。
# - CanfdChannel：上下文管理器。进入时打开设备、设置波特率、初始化并启动通道；
#   退出时复位通道、关闭设备（中途失败也会关闭已打开的设备）。
# - CanfdChannel.receive()：取出接收缓冲区中的帧，返回 (CAN ID, 数据, 设备时间) 列表。
# - capture(channel, on_frame, duration_s)：在指定时长内轮询并把每帧交给回调。
#
# 只有调用 load_dll() 时才需要 Windows 和 DLL；CanfdChannel 可传入替身 DLL 做离线测试
# （见 tests/test_acquisition_tools.py）。

"""USB CANFD 适配器（ZLG/创芯 ControlCANFD.dll）的 ctypes 封装。"""

from __future__ import annotations

import ctypes
import time
from ctypes import Structure, Union, byref, c_long, c_ubyte, c_uint, c_ulong, c_ulonglong, c_ushort, c_void_p
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_DLL_PATH = PROJECT_ROOT / "vendor" / "canfd" / "ControlCANFD.dll"

# 以下数值来自 ControlCANFD SDK 头文件
DEVICE_TYPE_USBCANFD = 41     # 设备类型码：USBCANFD 系列
STATUS_OK = 1                 # DLL 调用成功返回值
TYPE_CAN = 0                  # 经典 CAN
TYPE_CANFD = 1                # CANFD（雷达使用）
RX_BATCH = 256                # 每次最多读取的帧数

# SR75 的 CANFD 配置：仲裁段 1 Mbps，数据段 4 Mbps
DEFAULT_ABIT_BAUD = 1_000_000
DEFAULT_DBIT_BAUD = 4_000_000


class ZCAN_CANFD_FRAME(Structure):
    """单个 CANFD 帧的内存布局，对应 SDK 中 ZCAN_CANFD_FRAME。"""
    _fields_ = [
        ("can_id", c_uint, 29),   # CAN ID（11 或 29 位）
        ("err", c_uint, 1),       # 错误帧标志
        ("rtr", c_uint, 1),       # 远程帧标志
        ("eff", c_uint, 1),       # 扩展帧标志（1 = 29 位 ID）
        ("len", c_ubyte),         # 实际数据长度（CANFD 最大 64）
        ("brs", c_ubyte, 1),      # 速率切换标志（FD 高速段）
        ("esi", c_ubyte, 1),      # 错误状态指示
        ("__res", c_ubyte, 6),    # 保留位
        ("__res0", c_ubyte),      # 保留字节
        ("__res1", c_ubyte),      # 保留字节
        ("data", c_ubyte * 64),   # 数据负载（最大 64 字节）
    ]


class ZCAN_ReceiveFD_Data(Structure):
    """接收缓冲区元素：CANFD 帧 + 设备侧时间戳（微秒）。"""
    _fields_ = [("frame", ZCAN_CANFD_FRAME), ("timestamp", c_ulonglong)]


class _ZCAN_CHANNEL_CANFD_INIT_CONFIG(Structure):
    """CANFD 通道初始化参数。"""
    _fields_ = [
        ("acc_code", c_uint),     # 验收码（过滤器用）
        ("acc_mask", c_uint),     # 验收屏蔽码
        ("abit_timing", c_uint),  # 仲裁段位定时
        ("dbit_timing", c_uint),  # 数据段位定时
        ("brp", c_uint),          # 波特率预分频
        ("filter", c_ubyte),      # 过滤模式
        ("mode", c_ubyte),        # 工作模式（0 = 正常）
        ("pad", c_ushort),        # 对齐填充
        ("reserved", c_uint),     # 保留
    ]


class _ZCAN_CHANNEL_INIT_CONFIG(Union):
    _fields_ = [("canfd", _ZCAN_CHANNEL_CANFD_INIT_CONFIG)]


class ZCAN_CHANNEL_INIT_CONFIG(Structure):
    """通道初始化总配置：类型 + 具体参数。"""
    _fields_ = [("can_type", c_uint), ("config", _ZCAN_CHANNEL_INIT_CONFIG)]


class CanfdError(RuntimeError):
    """设备打开、配置或通道初始化失败。"""


def load_dll(path: Path = DEFAULT_DLL_PATH):
    """加载 ControlCANFD.dll。DLL 与 Python 的位数必须一致（随附的是 64 位）。"""
    if not hasattr(ctypes, "WinDLL"):
        raise CanfdError("USB CANFD 采集依赖 Windows 下的 ControlCANFD.dll，当前系统不支持。")
    if not Path(path).exists():
        raise CanfdError(f"找不到 DLL：{path}")
    try:
        dll = ctypes.WinDLL(str(path))
    except OSError as error:
        raise CanfdError(f"无法加载 {path}（请确认使用 64 位 Python 并已安装适配器驱动）：{error}") from error

    # 显式声明参数/返回类型，避免 ctypes 默认按 int 处理导致 64 位句柄被截断
    dll.ZCAN_OpenDevice.restype = c_void_p
    dll.ZCAN_SetAbitBaud.argtypes = (c_void_p, c_ulong, c_ulong)
    dll.ZCAN_SetDbitBaud.argtypes = (c_void_p, c_ulong, c_ulong)
    dll.ZCAN_SetCANFDStandard.argtypes = (c_void_p, c_ulong, c_ulong)
    dll.ZCAN_InitCAN.argtypes = (c_void_p, c_ulong, c_void_p)
    dll.ZCAN_InitCAN.restype = c_void_p
    dll.ZCAN_StartCAN.argtypes = (c_void_p,)
    dll.ZCAN_GetReceiveNum.argtypes = (c_void_p, c_ulong)
    dll.ZCAN_ReceiveFD.argtypes = (c_void_p, c_void_p, c_ulong, c_long)
    dll.ZCAN_ResetCAN.argtypes = (c_void_p,)
    dll.ZCAN_CloseDevice.argtypes = (c_void_p,)
    return dll


class CanfdChannel:
    """一个已启动的 CANFD 接收通道。

    用法：
        with CanfdChannel() as channel:
            for can_id, data, device_timestamp_us in channel.receive():
                ...
    """

    def __init__(self, dll=None, device_index: int = 0, channel_index: int = 0,
                 abit_baud: int = DEFAULT_ABIT_BAUD, dbit_baud: int = DEFAULT_DBIT_BAUD):
        self._dll = dll
        self.device_index = device_index
        self.channel_index = channel_index
        self.abit_baud = abit_baud
        self.dbit_baud = dbit_baud
        self._device = None
        self._channel = None

    def open(self) -> "CanfdChannel":
        dll = self._dll = self._dll or load_dll()
        device = dll.ZCAN_OpenDevice(DEVICE_TYPE_USBCANFD, self.device_index, 0)
        if not device:
            raise CanfdError("打开设备失败：请检查 USB 连接、驱动，以及是否有其他程序占用适配器。")
        self._device = device
        try:
            ok = dll.ZCAN_SetAbitBaud(device, self.channel_index, self.abit_baud) == STATUS_OK
            ok = dll.ZCAN_SetDbitBaud(device, self.channel_index, self.dbit_baud) == STATUS_OK and ok
            # 0 = ISO CANFD
            ok = dll.ZCAN_SetCANFDStandard(device, self.channel_index, 0) == STATUS_OK and ok
            if not ok:
                raise CanfdError("波特率设置失败。")

            config = ZCAN_CHANNEL_INIT_CONFIG()
            config.can_type = TYPE_CANFD
            config.config.canfd.mode = 0   # 正常工作模式
            channel = dll.ZCAN_InitCAN(device, self.channel_index, byref(config))
            if not channel:
                raise CanfdError("通道初始化失败。")
            self._channel = channel
            if dll.ZCAN_StartCAN(channel) != STATUS_OK:
                raise CanfdError("通道启动失败。")
        except BaseException:
            self.close()
            raise
        return self

    def receive(self, wait_ms: int = 100) -> list[tuple[int, bytes, int]]:
        """取出缓冲区中的帧（一次最多 RX_BATCH 帧）；没有数据时返回空列表。"""
        pending = self._dll.ZCAN_GetReceiveNum(self._channel, TYPE_CANFD)
        if pending <= 0:
            return []
        count = min(pending, RX_BATCH)
        buffer = (ZCAN_ReceiveFD_Data * count)()
        received = self._dll.ZCAN_ReceiveFD(self._channel, byref(buffer), count, wait_ms)
        frames = []
        for item in buffer[:max(received, 0)]:
            frame = item.frame
            frames.append((frame.can_id, bytes(frame.data[:min(frame.len, 64)]), item.timestamp))
        return frames

    def close(self) -> None:
        """先复位通道，再关闭设备；可重复调用。"""
        if self._channel:
            self._dll.ZCAN_ResetCAN(self._channel)
            self._channel = None
        if self._device:
            self._dll.ZCAN_CloseDevice(self._device)
            self._device = None

    def __enter__(self) -> "CanfdChannel":
        return self.open()

    def __exit__(self, *exc_info) -> None:
        self.close()


def capture(channel: CanfdChannel, on_frame, duration_s: float, idle_sleep_s: float = 0.01) -> int:
    """在 duration_s 秒内轮询通道，把每帧交给 on_frame(can_id, data, device_timestamp_us)。

    duration_s 为 0 表示一直采集到 Ctrl+C。返回收到的帧数。
    """
    frame_count = 0
    start = time.monotonic()
    while not duration_s or time.monotonic() - start < duration_s:
        frames = channel.receive()
        if not frames:
            # 缓冲区空时短暂休眠，降低 CPU 占用
            time.sleep(idle_sleep_s)
            continue
        for can_id, data, device_timestamp_us in frames:
            on_frame(can_id, data, device_timestamp_us)
        frame_count += len(frames)
    return frame_count
