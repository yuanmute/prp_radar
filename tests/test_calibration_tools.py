# 文件作用：不连接相机，验证标定工具中可离线检查的部分（需要 opencv-python 和 numpy，
# 未安装时自动跳过）：
# - utils：雷达 CSV 读取（含带对齐空格的历史表头）、时间窗筛选、URL 脱敏、棋盘格规格解析。
# - calibrate_joint.solve_extrinsics：用已知外参合成对应点，4 点和多点都应还原 R、t。
# - calibrate_joint 的对应点保存/读取往返一致。
# 运行：python -B -m unittest discover -s tests -v

"""标定工具的离线自动化测试。"""

import argparse
import contextlib
import io
import tempfile
import unittest
from pathlib import Path

try:
    import cv2
    import numpy as np
except ImportError:  # 离线时间配准不依赖这两个库
    cv2 = np = None

PROJECT_ROOT = Path(__file__).resolve().parents[1]


def project_temporary_directory():
    """把测试临时目录放在 ASCII 工作区，绕开中文用户临时路径兼容问题。"""
    return tempfile.TemporaryDirectory(dir=PROJECT_ROOT)


@unittest.skipIf(cv2 is None, "需要 opencv-python 和 numpy")
class CalibrationToolTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from scripts.calibration import calibrate_joint, utils
        cls.joint = calibrate_joint
        cls.utils = utils

    def test_radar_csv_with_padded_header(self):
        text = (
            "timestamp              , cluster_id, dist_long, dist_lat, height\n"
            "2026-05-25 19:39:42.519,         35,  9.95    , 0.30    , -1.5\n"
            "# 注释行\n"
            "2026-05-25 19:39:43.519,         36, 10.05    , -0.20   , 0.25\n"
            "2026-05-25 19:39:44.000,         37, bad      , 0.0     , 0.0\n"
        )
        with project_temporary_directory() as temp_dir:
            path = Path(temp_dir) / "radar.csv"
            path.write_text(text, encoding="utf-8")
            points, timestamps, metadata = self.utils.load_radar_targets_csv(str(path))
            windowed = self.utils.load_radar_csv_as_pointcloud(
                str(path), time_window=0.1, reference_timestamp="2026-05-25 19:39:42.500")

        np.testing.assert_allclose(points, [[9.95, 0.30, -1.5], [10.05, -0.20, 0.25]], rtol=1e-6)
        self.assertEqual(timestamps[0], "2026-05-25 19:39:42.519")
        self.assertEqual(metadata[1]["cluster_id"], "36")
        self.assertEqual(len(windowed), 1)

    def test_radar_csv_missing_column(self):
        with project_temporary_directory() as temp_dir:
            path = Path(temp_dir) / "radar.csv"
            path.write_text("timestamp,dist_long,dist_lat\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "height"):
                self.utils.load_radar_targets_csv(str(path))

    def test_redact_url(self):
        redact = self.utils.redact_url
        self.assertEqual(redact("rtsp://admin:p@ss@10.0.0.2:554/s0"), "rtsp://10.0.0.2:554/s0")
        self.assertEqual(redact("rtsp://10.0.0.2/s0"), "rtsp://10.0.0.2/s0")

    def test_connect_rtsp_rejects_placeholder(self):
        with self.assertRaises(ValueError):
            self.utils.connect_rtsp(self.utils.RTSP_URL_PLACEHOLDER)

    def test_parse_pattern(self):
        self.assertEqual(self.utils.parse_pattern("9x6"), (9, 6))
        for bad in ("9", "9x", "axb", "1x6"):
            with self.assertRaises(argparse.ArgumentTypeError):
                self.utils.parse_pattern(bad)

    def _synthetic(self, count):
        K = np.array([[1200.0, 0.0, 960.0], [0.0, 1200.0, 540.0], [0.0, 0.0, 1.0]])
        # 雷达坐标（前 x、左 y、上 z）到相机坐标（右 x、下 y、前 z），再加小角度和平移
        base = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])
        R_true = cv2.Rodrigues(np.array([0.02, -0.03, 0.01]))[0] @ base
        t_true = np.array([[0.10], [-0.20], [0.05]])
        rng = np.random.default_rng(7)
        points = np.column_stack([
            rng.uniform(5.0, 25.0, count), rng.uniform(-4.0, 4.0, count), rng.uniform(-1.0, 2.0, count),
        ]).astype(np.float32)
        camera = (R_true @ points.T + t_true).T
        pixels = (K @ camera.T).T
        pixels = (pixels[:, :2] / pixels[:, 2:3]).astype(np.float32)
        return K, R_true, t_true, points, pixels

    def test_solve_extrinsics_recovers_pose(self):
        # 4、5 个不共面点曾因 SOLVEPNP_ITERATIVE 的 DLT 初值要求而直接报错
        for count in (4, 5, 6, 12):
            with self.subTest(points=count):
                K, R_true, t_true, points, pixels = self._synthetic(count)
                with contextlib.redirect_stdout(io.StringIO()):
                    R, t, error = self.joint.solve_extrinsics(K, np.zeros(5), points, pixels)
                self.assertLess(error, 0.05)
                if count >= 6:
                    np.testing.assert_allclose(R, R_true, atol=1e-3)
                    np.testing.assert_allclose(t, t_true, atol=1e-2)

    def test_solve_extrinsics_rejects_too_few_points(self):
        K, _, _, points, pixels = self._synthetic(3)
        with self.assertRaises(ValueError):
            self.joint.solve_extrinsics(K, np.zeros(5), points, pixels)

    def test_correspondences_round_trip(self):
        _, _, _, points, pixels = self._synthetic(6)
        with project_temporary_directory() as temp_dir, contextlib.redirect_stdout(io.StringIO()):
            path = str(Path(temp_dir) / "points.csv")
            self.joint.save_correspondences(path, points, pixels)
            loaded_points, loaded_pixels = self.joint.load_correspondences(path)
        np.testing.assert_allclose(loaded_points, points, atol=1e-5)
        np.testing.assert_allclose(loaded_pixels, pixels, atol=1e-3)


if __name__ == "__main__":
    unittest.main()
