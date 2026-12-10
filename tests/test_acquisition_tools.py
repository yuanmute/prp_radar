# 文件作用：不连接硬件，验证雷达采集链路中可离线检查的部分：
# - udp_receiver.iter_canfd_frames：网关包拆帧、错误帧标志和格式校验。
# - zlg_canfd.CanfdChannel：用替身 DLL 检查初始化顺序、收帧和失败时的资源释放。
# - radar_demo.run / radar_demo_calib.run：替身 DLL 回放协议例帧，检查生成的 CSV。
# - sr75_protocol：坏帧不中断采集、ClusterLogWriter 无数据时不留空文件。
# 运行：python -B -m unittest discover -s tests -v

"""雷达采集工具的离线自动化测试。"""

import contextlib
import csv
import io
import tempfile
import unittest
from pathlib import Path

from scripts.acquisition import radar_demo, radar_demo_calib
from scripts.acquisition.radar_demo_calib import FilterConfig, apply_calib, is_reliable
from scripts.acquisition.sr75_protocol import (
    CLUSTER_CSV_HEADER,
    MSG_DATA,
    MSG_RADAR_STATE,
    MSG_STATUS,
    ClusterLogWriter,
    ClusterStreamDecoder,
    decode_cluster,
)
from scripts.acquisition.udp_receiver import iter_canfd_frames
from scripts.acquisition.zlg_canfd import CanfdChannel, CanfdError, capture

PROJECT_ROOT = Path(__file__).resolve().parents[1]
# 协议 2.3 节点云例帧：26 m / -23.8 m / 9.45 m/s / 0 m，RCS 128
CLUSTER_EXAMPLE = bytes([0x57, 0x4E, 0xC2, 0x0C, 0x7F, 0x60, 0x00, 0x80])
CLUSTER_STATUS_EXAMPLE = bytes([0x01, 0x20, 0x02, 0x04, 0x00, 0x00, 0x00, 0x80])


def project_temporary_directory():
    """把测试临时目录放在 ASCII 工作区，绕开中文用户临时路径兼容问题。"""
    return tempfile.TemporaryDirectory(dir=PROJECT_ROOT)


def gateway_frame(can_id, data, timestamp_us=1234, info=0x10, channel=0):
    frame = bytearray(80)
    frame[0:8] = timestamp_us.to_bytes(8, "big")
    frame[8:12] = can_id.to_bytes(4, "big")
    frame[12:14] = info.to_bytes(2, "big")
    frame[14] = channel
    frame[15] = len(data)
    frame[16:16 + len(data)] = data
    return bytes(frame)


def gateway_packet(*frames):
    payload = b"".join(frames)
    return bytes([0x55, 0x01, 0, 0]) + len(payload).to_bytes(2, "big") + payload + b"\x00"


class FakeDll:
    """ControlCANFD.dll 的替身：按批次回放预置的帧，并记录调用顺序。"""

    def __init__(self, batches=(), open_handle=0x1000, baud_status=1, channel_handle=0x2000):
        self.batches = [list(batch) for batch in batches]
        self.open_handle = open_handle
        self.baud_status = baud_status
        self.channel_handle = channel_handle
        self.calls = []

    def ZCAN_OpenDevice(self, device_type, index, reserved):
        self.calls.append("open")
        return self.open_handle

    def ZCAN_SetAbitBaud(self, device, channel, baud):
        self.calls.append(("abit", baud))
        return self.baud_status

    def ZCAN_SetDbitBaud(self, device, channel, baud):
        self.calls.append(("dbit", baud))
        return self.baud_status

    def ZCAN_SetCANFDStandard(self, device, channel, standard):
        return 1

    def ZCAN_InitCAN(self, device, channel, config):
        self.calls.append("init")
        return self.channel_handle

    def ZCAN_StartCAN(self, channel):
        self.calls.append("start")
        return 1

    def ZCAN_GetReceiveNum(self, channel, can_type):
        return len(self.batches[0]) if self.batches else 0

    def ZCAN_ReceiveFD(self, channel, buffer_ref, count, wait_ms):
        batch = self.batches.pop(0)
        buffer = buffer_ref._obj
        for item, (can_id, data, timestamp) in zip(buffer, batch):
            item.frame.can_id = can_id
            item.frame.len = len(data)
            for index, value in enumerate(data):
                item.frame.data[index] = value
            item.timestamp = timestamp
        return len(batch)

    def ZCAN_ResetCAN(self, channel):
        self.calls.append("reset")
        return 1

    def ZCAN_CloseDevice(self, device):
        self.calls.append("close")
        return 1


def example_batches():
    """0x201（点云模式）→ 0x600 状态 → 0x701（2 个目标 + 1 个 0xCC 补齐槽）。"""
    state = bytearray(8)
    state[5] = 2 << 2
    return [
        [(MSG_RADAR_STATE, bytes(state), 100)],
        [(MSG_STATUS, CLUSTER_STATUS_EXAMPLE, 200),
         (MSG_DATA, CLUSTER_EXAMPLE * 2 + b"\xCC" * 8, 300)],
    ]


class GatewayPacketTests(unittest.TestCase):
    def test_splits_frames_and_reads_fields(self):
        packet = gateway_packet(
            gateway_frame(MSG_STATUS, CLUSTER_STATUS_EXAMPLE, timestamp_us=5),
            gateway_frame(MSG_DATA, CLUSTER_EXAMPLE * 2, timestamp_us=6, channel=1),
        )
        frames = list(iter_canfd_frames(packet))
        self.assertEqual([f.can_id for f in frames], [MSG_STATUS, MSG_DATA])
        self.assertEqual(frames[1].timestamp_us, 6)
        self.assertEqual(frames[1].channel, 1)
        self.assertEqual(frames[1].data, CLUSTER_EXAMPLE * 2)
        self.assertTrue(frames[1].is_fd)
        self.assertFalse(frames[1].is_error)

    def test_error_flag(self):
        packet = gateway_packet(gateway_frame(MSG_DATA, CLUSTER_EXAMPLE, info=0x80))
        self.assertTrue(next(iter_canfd_frames(packet)).is_error)

    def test_oversized_length_is_clamped(self):
        frame = bytearray(gateway_frame(MSG_DATA, CLUSTER_EXAMPLE))
        frame[15] = 200
        self.assertEqual(len(next(iter_canfd_frames(gateway_packet(bytes(frame)))).data), 64)

    def test_rejects_malformed_packets(self):
        good = gateway_packet(gateway_frame(MSG_DATA, CLUSTER_EXAMPLE))
        for bad in (b"\x55\x01", b"\xAA" + good[1:], b"\x55\x02" + good[2:], good[:-10]):
            with self.assertRaises(ValueError):
                list(iter_canfd_frames(bad))


class CanfdChannelTests(unittest.TestCase):
    def test_open_receive_close(self):
        dll = FakeDll(example_batches())
        with CanfdChannel(dll) as channel:
            first = channel.receive()
            second = channel.receive()
            self.assertEqual(channel.receive(), [])
        self.assertEqual(first, [(MSG_RADAR_STATE, example_batches()[0][0][1], 100)])
        self.assertEqual(second[1], (MSG_DATA, CLUSTER_EXAMPLE * 2 + b"\xCC" * 8, 300))
        self.assertEqual(dll.calls[0], "open")
        self.assertIn(("abit", 1_000_000), dll.calls)
        self.assertIn(("dbit", 4_000_000), dll.calls)
        self.assertEqual(dll.calls[-4:], ["init", "start", "reset", "close"])

    def test_open_failure(self):
        dll = FakeDll(open_handle=0)
        with self.assertRaises(CanfdError):
            CanfdChannel(dll).open()
        self.assertNotIn("close", dll.calls)

    def test_device_closed_when_setup_fails(self):
        for dll in (FakeDll(baud_status=0), FakeDll(channel_handle=0)):
            with self.assertRaises(CanfdError):
                CanfdChannel(dll).open()
            self.assertEqual(dll.calls[-1], "close")
            self.assertNotIn("start", dll.calls)

    def test_capture_passes_frames_to_callback(self):
        seen = []
        with CanfdChannel(FakeDll(example_batches())) as channel:
            count = capture(channel, lambda *frame: seen.append(frame), duration_s=0.05,
                            idle_sleep_s=0.001)
        self.assertEqual(count, 3)
        self.assertEqual([frame[0] for frame in seen], [MSG_RADAR_STATE, MSG_STATUS, MSG_DATA])


class UsbCaptureTests(unittest.TestCase):
    def test_radar_demo_writes_log(self):
        with project_temporary_directory() as temp_dir, contextlib.redirect_stdout(io.StringIO()):
            path = radar_demo.run(0.05, quiet=True, output_dir=Path(temp_dir),
                                  dll=FakeDll(example_batches()))
            with path.open(encoding="utf-8", newline="") as file:
                rows = list(csv.DictReader(file))
        # 两个目标，0xCC 补齐槽不写入
        self.assertEqual(len(rows), 2)
        self.assertEqual(list(rows[0].keys()), CLUSTER_CSV_HEADER)
        self.assertEqual(rows[0]["dist_long"], "26.0")
        self.assertEqual(rows[0]["vrel_long"], "9.45")
        self.assertEqual(rows[0]["meas_counter"], "516")
        self.assertEqual(rows[0]["device_timestamp_us"], "300")
        self.assertTrue(rows[0]["host_timestamp_ns"].isdigit())

    def test_no_data_leaves_no_file(self):
        with project_temporary_directory() as temp_dir, contextlib.redirect_stdout(io.StringIO()):
            path = radar_demo.run(0.02, quiet=True, output_dir=Path(temp_dir), dll=FakeDll())
            self.assertIsNone(path)
            self.assertEqual(list(Path(temp_dir).iterdir()), [])

    def test_radar_demo_calib_filters_reliable_points(self):
        config = FilterConfig(ref_dist=26.0, long_tol=1.0, rcs_min=100, lat_max=30.0,
                              yaw_deg=0.0, tx=0.5, ty=-0.5)
        with project_temporary_directory() as temp_dir, contextlib.redirect_stdout(io.StringIO()):
            temp = Path(temp_dir)
            raw_path, calib_path = radar_demo_calib.run(
                0.05, config, quiet=True, raw_dir=temp / "raw", calib_dir=temp / "calib",
                dll=FakeDll(example_batches()))
            with calib_path.open(encoding="utf-8", newline="") as file:
                calib_rows = list(csv.DictReader(file))
            self.assertTrue(raw_path.exists())
        self.assertEqual(len(calib_rows), 2)
        self.assertEqual(calib_rows[0]["x_veh"], "26.5")
        self.assertEqual(calib_rows[0]["y_veh"], "-24.3")

        strict = FilterConfig(ref_dist=10.0)
        with project_temporary_directory() as temp_dir, contextlib.redirect_stdout(io.StringIO()):
            temp = Path(temp_dir)
            raw_path, calib_path = radar_demo_calib.run(
                0.05, strict, quiet=True, raw_dir=temp / "raw", calib_dir=temp / "calib",
                dll=FakeDll(example_batches()))
            self.assertIsNotNone(raw_path)
            self.assertIsNone(calib_path)


class FilterTests(unittest.TestCase):
    def test_is_reliable_window(self):
        config = FilterConfig(ref_dist=10.0, long_tol=2.0, rcs_min=200, lat_max=1.5)
        self.assertTrue(is_reliable(10.0, 0.0, 200, config))
        self.assertTrue(is_reliable(12.0, -1.5, 250, config))
        self.assertFalse(is_reliable(12.1, 0.0, 250, config))
        self.assertFalse(is_reliable(10.0, 0.0, 199, config))
        self.assertFalse(is_reliable(10.0, 1.6, 250, config))

    def test_apply_calib_rotates_then_translates(self):
        x, y = apply_calib(1.0, 0.0, FilterConfig(yaw_deg=90.0, tx=0.5, ty=0.25))
        self.assertAlmostEqual(x, 0.5)
        self.assertAlmostEqual(y, 1.25)


class DecoderRobustnessTests(unittest.TestCase):
    def test_short_frame_is_skipped_not_raised(self):
        clusters, messages = [], []
        decoder = ClusterStreamDecoder(lambda *args: clusters.append(args), log=messages.append,
                                       verbose=False)
        decoder.handle(MSG_STATUS, b"\x01\x02")          # 状态帧长度不足
        decoder.handle(MSG_DATA, CLUSTER_EXAMPLE)        # 后续正常帧仍被处理
        self.assertEqual(decoder.bad_frames, 1)
        self.assertEqual(len(clusters), 1)
        self.assertTrue(any("跳过" in message for message in messages))

    def test_log_writer_is_lazy(self):
        with project_temporary_directory() as temp_dir:
            path = Path(temp_dir) / "sub" / "log.csv"
            with ClusterLogWriter(path) as log:
                self.assertFalse(path.exists())
                log.write_cluster(decode_cluster(CLUSTER_EXAMPLE), meas_counter=7)
            self.assertEqual(log.rows, 1)
            with path.open(encoding="utf-8", newline="") as file:
                rows = list(csv.reader(file))
        self.assertEqual(rows[0], CLUSTER_CSV_HEADER)
        self.assertEqual(len(rows[1]), len(CLUSTER_CSV_HEADER))


if __name__ == "__main__":
    unittest.main()
