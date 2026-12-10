# 文件作用：使用 unittest 自动验证离线时间配准模块的时钟拟合、
# 异常匹配状态和模拟会话完整输出，不连接相机或雷达硬件。
#
# 重要函数与测试方法：
# - project_temporary_directory()：在项目目录内创建临时工作区，结束后自动
#   清理，供各项测试保存模拟输入和结果。
# - ClockModelTests.test_single_anchor_corrects_fixed_offset()：验证单个锚点能
#   校正固定时间偏移，并记录正确的锚点数量。
# - ClockModelTests.test_multiple_anchors_recover_drift()：验证多个锚点能恢复
#   线性漂移，校正后时间与预期值的偏差不超过测试容差。
# - MatchingTests.test_outside_tolerance_is_reported()：验证最近周期超出允许
#   时间差时返回 outside_tolerance，且仍统计时间窗口内周期。
# - MatchingTests.test_no_radar_is_reported()：验证没有雷达周期时返回 no_radar。
# - EndToEndTests.test_simulated_session_runs_end_to_end()：生成模拟会话并完整
#   配准，检查匹配率、时间差、CSV/JSON 输出以及保存报告的一致性。
#
# 运行入口：python -B -m unittest discover -s tests -v，共 5 项现有测试。

"""时间配准模块的离线自动化测试。"""

import csv
import json
import tempfile
import unittest
from pathlib import Path

from scripts.alignment.simulate_session import generate_session
from scripts.alignment.time_alignment import (
    ClockModel,
    align_records,
    fit_clock_model,
    run_alignment,
)


PROJECT_ROOT = Path(__file__).resolve().parents[1]

def project_temporary_directory():
    """把测试临时目录放在 ASCII 工作区，绕开中文用户临时路径兼容问题。"""

    return tempfile.TemporaryDirectory(dir=PROJECT_ROOT)


class ClockModelTests(unittest.TestCase):
    def test_single_anchor_corrects_fixed_offset(self):
        with project_temporary_directory() as temp_dir:
            anchor_path = Path(temp_dir) / "anchors.csv"
            with anchor_path.open("w", encoding="utf-8", newline="") as file:
                writer = csv.DictWriter(
                    file,
                    fieldnames=["camera_timestamp_ns", "radar_timestamp_ns"],
                )
                writer.writeheader()
                writer.writerow(
                    {"camera_timestamp_ns": 1_000_000_000, "radar_timestamp_ns": 1_080_000_000}
                )

            model = fit_clock_model(anchor_path)
            self.assertEqual(model.radar_to_camera(1_080_000_000), 1_000_000_000)
            self.assertEqual(model.anchor_count, 1)

    def test_multiple_anchors_recover_drift(self):
        with project_temporary_directory() as temp_dir:
            anchor_path = Path(temp_dir) / "anchors.csv"
            radar_reference = 1_700_000_000_080_000_000
            camera_reference = 1_700_000_000_000_000_000
            radar_scale = 1.00012
            with anchor_path.open("w", encoding="utf-8", newline="") as file:
                writer = csv.DictWriter(
                    file,
                    fieldnames=["camera_timestamp_ns", "radar_timestamp_ns"],
                )
                writer.writeheader()
                for second in range(10):
                    writer.writerow(
                        {
                            "camera_timestamp_ns": camera_reference + second * 1_000_000_000,
                            "radar_timestamp_ns": radar_reference + round(
                                second * 1_000_000_000 * radar_scale
                            ),
                        }
                    )

            model = fit_clock_model(anchor_path)
            corrected = model.radar_to_camera(
                radar_reference + round(9 * 1_000_000_000 * radar_scale)
            )
            self.assertLessEqual(abs(corrected - (camera_reference + 9_000_000_000)), 2)
            self.assertEqual(model.anchor_count, 10)


class MatchingTests(unittest.TestCase):
    def test_outside_tolerance_is_reported(self):
        camera = [{"frame_id": "f1", "image_path": "f1.pgm", "_timestamp_ns": "100"}]
        radar = [{"cycle_id": "r1", "_timestamp_ns": "250"}]
        matches = align_records(camera, radar, ClockModel(), max_delta_ns=100, window_ns=200)
        self.assertEqual(matches[0]["status"], "outside_tolerance")
        self.assertEqual(matches[0]["window_count"], 1)

    def test_no_radar_is_reported(self):
        camera = [{"frame_id": "f1", "image_path": "f1.pgm", "_timestamp_ns": "100"}]
        matches = align_records(camera, [], ClockModel(), max_delta_ns=100, window_ns=200)
        self.assertEqual(matches[0]["status"], "no_radar")


class EndToEndTests(unittest.TestCase):
    def test_simulated_session_runs_end_to_end(self):
        with project_temporary_directory() as temp_dir:
            session_dir = Path(temp_dir) / "demo"
            truth = generate_session(
                session_dir,
                duration_s=3.0,
                drop_rate=0.0,
                radar_offset_ms=80.0,
                radar_drift_ppm=120.0,
            )
            report = run_alignment(session_dir, max_delta_ms=60.0, window_ms=100.0)

            self.assertEqual(report["camera_frame_count"], truth["camera_frame_count"])
            self.assertGreater(report["match_rate"], 0.95)
            self.assertLessEqual(report["max_abs_delta_ms"], 50.0)
            self.assertLessEqual(
                report["simulation_reference"]["max_abs_delta_ms"],
                50.0,
            )
            output_dir = session_dir / "derived" / "time_alignment"
            self.assertTrue((output_dir / "matches.csv").exists())
            self.assertTrue((output_dir / "aligned_targets.csv").exists())
            self.assertTrue((output_dir / "alignment_report.json").exists())

            with (output_dir / "alignment_report.json").open("r", encoding="utf-8") as file:
                saved_report = json.load(file)
            self.assertEqual(saved_report["matched_frame_count"], report["matched_frame_count"])


if __name__ == "__main__":
    unittest.main()
