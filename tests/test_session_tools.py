# 文件作用：验证真实采集会话工具链，不连接硬件：
# - radar_log_to_session：按 meas_counter / cluster_id 重置分周期、新旧日志格式、
#   会话清单写入，以及与 camera_recorder.FrameLog 生成的帧表一起跑通 time_alignment。
# - camera_recorder：帧表格式与 URL 脱敏。
# - sr75_protocol：CSV 行与表头列数一致、host_timestamp_ns 写入末列。
# 运行：python -B -m unittest discover -s tests -v

"""会话录制与转换工具的离线自动化测试。"""

import csv
import json
import tempfile
import unittest
from pathlib import Path

from scripts.acquisition.camera_recorder import FrameLog, redact_url
from scripts.acquisition.sr75_protocol import CLUSTER_CSV_HEADER, cluster_csv_row, decode_cluster
from scripts.alignment.radar_log_to_session import convert, split_cycles
from scripts.alignment.time_alignment import run_alignment

PROJECT_ROOT = Path(__file__).resolve().parents[1]
LEGACY_HEADER = CLUSTER_CSV_HEADER[:11]
START_NS = 1_780_000_000_000_000_000


def project_temporary_directory():
    """把测试临时目录放在 ASCII 工作区，绕开中文用户临时路径兼容问题。"""
    return tempfile.TemporaryDirectory(dir=PROJECT_ROOT)


def _row(cluster_id, meas_counter="", host_ns=""):
    return {"cluster_id": str(cluster_id), "meas_counter": str(meas_counter),
            "host_timestamp_ns": str(host_ns)}


def _write_radar_log(path, cycles=20, targets=3, period_ms=72, with_new_columns=True):
    """生成一份与采集脚本同格式的日志：每周期 targets 个目标、周期内间隔 1 ms。"""
    cluster = decode_cluster(bytes([0x57, 0x4E, 0xC2, 0x0C, 0x7F, 0x60, 0x00, 0x80]))
    with path.open("w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(CLUSTER_CSV_HEADER if with_new_columns else LEGACY_HEADER)
        for cycle in range(cycles):
            for target in range(targets):
                host_ns = START_NS + cycle * period_ms * 1_000_000 + target * 1_000_000
                row = cluster_csv_row("2026-05-25 19:39:42.508", cluster,
                                      meas_counter=1000 + cycle, sensor_id=0,
                                      device_timestamp_us=5_000_000 + cycle * period_ms * 1000,
                                      host_timestamp_ns=host_ns)
                row[1] = target  # cluster_id
                writer.writerow(row if with_new_columns else row[:11])


class CycleSplitTests(unittest.TestCase):
    def test_meas_counter_splits_cycles(self):
        rows = [_row(0, 7), _row(1, 7), _row(0, 8), _row(5, 9), _row(6, 9)]
        cycles, method = split_cycles(rows)
        self.assertEqual(method, "meas_counter")
        self.assertEqual([len(c) for c in cycles], [2, 1, 2])

    def test_cluster_id_reset_used_without_counter(self):
        rows = [_row(0), _row(1), _row(2), _row(0), _row(1), _row(152), _row(153)]
        cycles, method = split_cycles(rows)
        self.assertEqual(method, "cluster_id_reset")
        # 0,1,2 | 0,1,152,153（152 仍在递增，同一周期）
        self.assertEqual([len(c) for c in cycles], [3, 4])


class ConvertTests(unittest.TestCase):
    def test_new_log_converts_and_aligns_with_camera(self):
        with project_temporary_directory() as temp_dir:
            temp = Path(temp_dir)
            log_path = temp / "radar_log.csv"
            _write_radar_log(log_path)
            session = temp / "session"

            # 相机：30 fps，与雷达同一主机时钟
            frame_log = FrameLog(session, "jpg")
            for i in range(40):
                frame_log.write(object(), START_NS + i * 33_333_333 + 5_000_000,
                                imwrite=lambda path, frame: Path(path).write_bytes(b"x") > 0)
            frame_log.close()

            summary = convert(log_path, session)
            self.assertEqual(summary["cycle_split_method"], "meas_counter")
            self.assertEqual(summary["cycle_count"], 20)
            self.assertEqual(summary["target_count"], 60)
            self.assertAlmostEqual(summary["median_cycle_period_ms"], 72.0)
            self.assertEqual(summary["warnings"], [])

            with (session / "radar" / "radar_cycles.csv").open(encoding="utf-8") as file:
                cycles = list(csv.DictReader(file))
            self.assertEqual(cycles[1]["source_timestamp_ns"], str((5_000_000 + 72_000) * 1000))
            self.assertEqual(cycles[1]["host_spread_ms"], "2.0")

            manifest = json.loads((session / "session_manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(manifest["streams"]["radar"]["match_timestamp_column"], "host_timestamp_ns")
            self.assertEqual(manifest["streams"]["camera"]["match_timestamp_column"], "host_timestamp_ns")

            report = run_alignment(session, max_delta_ms=40.0)
            self.assertEqual(report["camera_frame_count"], 40)
            self.assertEqual(report["status_counts"]["no_radar"], 0)
            self.assertLessEqual(report["max_abs_delta_ms"], 36.0 + 1e-6)
            self.assertGreater(report["match_rate"], 0.9)
            with (session / "derived" / "time_alignment" / "aligned_targets.csv").open(encoding="utf-8") as file:
                aligned = list(csv.DictReader(file))
            self.assertEqual(aligned[0]["dist_long_m"], "26.0")

    def test_legacy_log_warns_and_uses_cluster_reset(self):
        with project_temporary_directory() as temp_dir:
            temp = Path(temp_dir)
            log_path = temp / "legacy.csv"
            # 旧日志的时间是文本列；_write_radar_log 写的文本相同，只检查结构
            _write_radar_log(log_path, cycles=5, with_new_columns=False)
            summary = convert(log_path, temp / "session")
            self.assertEqual(summary["cycle_split_method"], "cluster_id_reset")
            self.assertEqual(summary["cycle_count"], 5)
            joined = " ".join(summary["warnings"])
            self.assertIn("decoder_version", joined)
            self.assertIn("host_timestamp_ns", joined)
            self.assertIn("camera_frames.csv", joined)

    def test_legacy_padding_rows_are_removed(self):
        with project_temporary_directory() as temp_dir:
            temp = Path(temp_dir)
            log_path = temp / "legacy.csv"
            _write_radar_log(log_path, cycles=4, with_new_columns=False)
            # 旧解码把 0xCC 补齐槽写成的假目标
            with log_path.open("a", encoding="utf-8", newline="") as file:
                file.write("2026-05-25 19:39:43.181,204,227.65000000000003,11.400000000000006,"
                           "227.93525944881807,2.8667986891715755,76.75,-38.5,204,1,0\n")
            summary = convert(log_path, temp / "session")
            self.assertEqual(summary["removed_padding_rows"], 1)
            self.assertEqual(summary["target_count"], 12)
            self.assertIn("0xCC", " ".join(summary["warnings"]))


class RecorderTests(unittest.TestCase):
    def test_redact_url(self):
        self.assertEqual(redact_url("rtsp://admin:pw@10.0.0.2:554/s0"), "rtsp://10.0.0.2:554/s0")
        self.assertEqual(redact_url("rtsp://10.0.0.2/s0"), "rtsp://10.0.0.2/s0")
        self.assertEqual(redact_url("rtsp://admin:p@ss@10.0.0.2:554/s0"), "rtsp://10.0.0.2:554/s0")

    def test_frame_log_rows(self):
        with project_temporary_directory() as temp_dir:
            log = FrameLog(Path(temp_dir), "png")
            log.write(object(), 123, 40.0, imwrite=lambda path, frame: True)
            log.close()
            with (Path(temp_dir) / "camera" / "camera_frames.csv").open(encoding="utf-8") as file:
                rows = list(csv.DictReader(file))
            self.assertEqual(rows[0]["frame_id"], "frame_000000")
            self.assertEqual(rows[0]["host_timestamp_ns"], "123")
            self.assertEqual(rows[0]["image_path"], "camera/frames/frame_000000.png")


class CsvRowTests(unittest.TestCase):
    def test_row_matches_header(self):
        cluster = decode_cluster(bytes([0x57, 0x4E, 0xC2, 0x0C, 0x7F, 0x60, 0x00, 0x80]))
        row = cluster_csv_row("t", cluster, host_timestamp_ns=42)
        self.assertEqual(len(row), len(CLUSTER_CSV_HEADER))
        self.assertEqual(CLUSTER_CSV_HEADER[-1], "host_timestamp_ns")
        self.assertEqual(row[-1], 42)


if __name__ == "__main__":
    unittest.main()
