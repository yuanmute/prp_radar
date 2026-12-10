# 文件作用：用 SR75 通信协议 8.0 中的解析例帧验证 sr75_protocol 解码结果，
# 并覆盖 CANFD 0xCC 补齐、雷达 ID 偏移、输出模式检测等采集链路行为。
# 不连接硬件。运行：python -B -m unittest discover -s tests -v

"""SR75 报文解析的离线自动化测试。"""

import unittest

from scripts.acquisition.sr75_protocol import (
    MSG_DATA,
    MSG_RADAR_STATE,
    MSG_STATUS,
    OUTPUT_TYPE_CLUSTER,
    OUTPUT_TYPE_OBJECT,
    ClusterStreamDecoder,
    ObjectAssembler,
    decode_cluster,
    decode_cluster_status,
    decode_object_frame0,
    decode_object_frame1,
    decode_object_status,
    decode_radar_state,
    iter_target_slots,
    split_message_id,
)

# 协议 2.3 节 0x701 点云解析示例
CLUSTER_EXAMPLE = bytes([0x57, 0x4E, 0xC2, 0x0C, 0x7F, 0x60, 0x00, 0x80])
# 协议 2.2 节 0x600 点云状态示例（表格中字节 7 为 0x80）
CLUSTER_STATUS_EXAMPLE = bytes([0x01, 0x20, 0x02, 0x04, 0x00, 0x00, 0x00, 0x80])
# 协议 2.4 节 0x600 轨迹状态示例
OBJECT_STATUS_EXAMPLE = bytes([0x21, 0x01, 0x02, 0x00, 0x91, 0x00, 0x00, 0x80])
# 协议 2.5 节 0x701 轨迹两帧示例
OBJECT_FRAME0_EXAMPLE = bytes([0x57, 0x4E, 0xC2, 0x0C, 0x7E, 0x60, 0x00, 0x62])
OBJECT_FRAME1_EXAMPLE = bytes([0xD7, 0x4E, 0xD4, 0x15, 0x09, 0x88, 0x04, 0x00])


def radar_state_bytes(output_type: int, sensor_id: int = 0) -> bytes:
    data = bytearray(8)
    data[4] = sensor_id & 0x07
    data[5] = (output_type & 0x03) << 2
    data[6] = 0x02  # CANFD 帧
    return bytes(data)


class ProtocolExampleTests(unittest.TestCase):
    def test_cluster_example_frame(self):
        c = decode_cluster(CLUSTER_EXAMPLE)
        self.assertEqual(c.cluster_id, 87)
        self.assertAlmostEqual(c.dist_long, 26.0)
        self.assertAlmostEqual(c.dist_lat, -23.8)
        self.assertAlmostEqual(c.vrel_long, 9.45)
        self.assertAlmostEqual(c.height, 0.0)
        self.assertEqual(c.dyn_prop, 0)
        self.assertEqual(c.rcs, 128)
        self.assertAlmostEqual(c.radial_distance, 35.2483, places=3)

    def test_cluster_status_example(self):
        s = decode_cluster_status(CLUSTER_STATUS_EXAMPLE)
        self.assertEqual(s.nof_objects, 288)
        self.assertEqual(s.meas_counter, 516)
        self.assertEqual(s.interface_version, 0)
        self.assertEqual(s.subframe_number, 0)

    def test_object_status_example(self):
        s = decode_object_status(OBJECT_STATUS_EXAMPLE)
        self.assertEqual(s.nof_objects, 33)
        self.assertEqual(s.meas_counter, 258)
        self.assertAlmostEqual(s.car_speed, -5.5)

    def test_object_frame0_example(self):
        f = decode_object_frame0(OBJECT_FRAME0_EXAMPLE)
        self.assertEqual(f.object_id, 87)
        self.assertAlmostEqual(f.dist_y, 26.0)
        self.assertAlmostEqual(f.dist_x, -23.8)
        self.assertAlmostEqual(f.vrel_y, -1.75)
        self.assertAlmostEqual(f.vrel_x, 0.0)
        self.assertEqual(f.dyn_prop, 0)
        self.assertEqual(f.rcs, 98)

    def test_object_frame1_example(self):
        f = decode_object_frame1(OBJECT_FRAME1_EXAMPLE)
        self.assertEqual(f.object_id, 87)
        self.assertAlmostEqual(f.dist_z, 1.5)
        self.assertAlmostEqual(f.rz_mean, 2.1)
        self.assertAlmostEqual(f.rz_std, 2.2)
        self.assertEqual(f.rz_counts, (6, 2, 0, 1, 0))

    def test_object_assembler_pairs_frames(self):
        asm = ObjectAssembler()
        asm.start_cycle()
        asm.feed(OBJECT_FRAME0_EXAMPLE)
        asm.feed(OBJECT_FRAME1_EXAMPLE)
        tracks = asm.flush()
        self.assertEqual(len(tracks), 1)
        self.assertEqual(tracks[0].object_id, 87)
        self.assertAlmostEqual(tracks[0].frame1.dist_z, 1.5)

    def test_signal_ranges_match_protocol_table(self):
        lo = decode_cluster(bytes(8))
        hi = decode_cluster(bytes([0xFF] * 8))
        self.assertAlmostEqual(lo.dist_long, -100.0)
        self.assertAlmostEqual(hi.dist_long, 309.55)
        self.assertAlmostEqual(lo.dist_lat, -50.0)
        self.assertAlmostEqual(hi.dist_lat, 52.35)
        self.assertAlmostEqual(lo.vrel_long, -16.0)
        self.assertAlmostEqual(hi.vrel_long, 35.15)  # 10 位满值；协议表最大值 15.95 为有效范围
        self.assertAlmostEqual(lo.height, -64.0)
        self.assertAlmostEqual(hi.height, 63.75)
        self.assertEqual(hi.dyn_prop, 7)
        self.assertEqual(hi.cluster_class, 3)

    def test_fields_do_not_share_bits(self):
        # 单独置位 data[5] 低 6 位只影响高度，不应改变速度和动态属性
        base = decode_cluster(bytes([0, 0, 0, 0, 0, 0x00, 0, 0]))
        moved = decode_cluster(bytes([0, 0, 0, 0, 0, 0x3F, 0, 0]))
        self.assertEqual(base.vrel_long, moved.vrel_long)
        self.assertEqual(base.dyn_prop, moved.dyn_prop)
        self.assertNotEqual(base.height, moved.height)


class StreamTests(unittest.TestCase):
    def test_padding_slots_are_skipped(self):
        payload = CLUSTER_EXAMPLE * 5 + bytes([0xCC] * 8)
        self.assertEqual(len(list(iter_target_slots(payload))), 5)

    def test_sensor_id_offset(self):
        self.assertEqual(split_message_id(0x600), (MSG_STATUS, 0))
        self.assertEqual(split_message_id(0x711), (MSG_DATA, 1))
        self.assertEqual(split_message_id(0x271), (MSG_RADAR_STATE, 7))
        self.assertEqual(split_message_id(0x123), (0x123, None))

    def test_radar_state_output_type(self):
        self.assertEqual(decode_radar_state(radar_state_bytes(OUTPUT_TYPE_CLUSTER, 3)).output_type,
                         OUTPUT_TYPE_CLUSTER)
        st = decode_radar_state(radar_state_bytes(OUTPUT_TYPE_OBJECT, 3))
        self.assertEqual((st.output_type, st.sensor_id, st.canfd_frame), (OUTPUT_TYPE_OBJECT, 3, True))

    def test_stream_attaches_counter_and_skips_padding(self):
        got = []
        dec = ClusterStreamDecoder(lambda c, m, s, t: got.append((c.cluster_id, m, s, t)),
                                   log=lambda *_: None)
        dec.handle(0x600, CLUSTER_STATUS_EXAMPLE)
        dec.handle(0x701, CLUSTER_EXAMPLE * 7 + bytes([0xCC] * 8), device_timestamp_us=42)
        self.assertEqual(len(got), 7)
        self.assertEqual(got[0], (87, 516, 0, 42))

    def test_stream_refuses_object_mode(self):
        got, logs = [], []
        dec = ClusterStreamDecoder(lambda *a: got.append(a), log=logs.append)
        dec.handle(0x201, radar_state_bytes(OUTPUT_TYPE_OBJECT))
        dec.handle(0x600, OBJECT_STATUS_EXAMPLE)
        dec.handle(0x701, OBJECT_FRAME0_EXAMPLE + OBJECT_FRAME1_EXAMPLE)
        self.assertEqual(got, [])
        self.assertTrue(any("警告" in line for line in logs))


if __name__ == "__main__":
    unittest.main()
