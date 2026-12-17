"""用实际Qt面板解析板端EV记录；不打开串口、不发送运动命令。"""
import csv
import os
from pathlib import Path
import struct
import sys
import tempfile
import unittest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'pid_tuner'))
from PyQt5 import QtWidgets
from agv_observe_panel import ObservePanel


class Host:
    ser = None
    link = None

    def __init__(self):
        self.logs = []

    def log(self, line):
        self.logs.append(line)


class Observe35Test(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def setUp(self):
        self.host = Host()
        self.panel = ObservePanel(self.host)
        self.panel.timer.stop()

    def tearDown(self):
        self.panel.close_files()
        self.panel.close()
        self.panel.deleteLater()

    def feed(self, code, payload, length=None):
        self.panel.on_wire('EV 1 123000 %d %d %s 0 0' %
                           (code, len(payload) if length is None else length, payload.hex()))

    def test_back_center_does_not_count_as_first_pick(self):
        self.feed(0x35, struct.pack('<BBBBhhhBB', 6, 0, 0x31, 1, 3, -8, 32767, 3, 0))
        self.assertIn('B7对中2号物块', self.panel.data.text())
        self.assertIn('存料槽1', self.panel.data.text())
        self.assertNotIn('第0件', self.panel.data.text())

    def test_actual_user_packet_and_csv(self):
        frame = bytes.fromhex('39 35 01 01 11 01 64 00 32 00 00 00 01 00 72 FF')
        with tempfile.TemporaryDirectory() as directory:
            self.panel.start_session(directory)
            self.feed(0x35, frame[2:-2])
            self.assertEqual(self.host.logs, [])
            data = self.panel.last_frames[0x35]
            self.assertEqual((data['x'], data['y'], data['label'], data['job'], data['station']),
                             (100, 50, 1, 1, 1))
            self.assertIn('存料槽1', self.panel.data.text())
            self.assertIn('X向右/Y向下', self.panel.data.text())
            self.assertIn(frame.hex(' ').upper(), self.panel.data.text())
            self.panel.close_files()
            with (self.panel.directory / 'vision.csv').open(encoding='utf-8-sig', newline='') as f:
                row = next(csv.DictReader(f))
            self.assertNotIn(None, row)
            self.assertEqual(row['label'], '1')
            self.assertEqual(row['id'], '1')  # 按新版指令集，物料label就是车盘槽。
            self.assertEqual(row['frame_hex'], frame.hex().upper())

    def test_unknown_yaw_preserves_xy(self):
        self.feed(0x35, struct.pack('<BBBBhhhBB', 1, 1, 0x21, 1, 15, 31, 32767, 2, 0))
        self.assertEqual(self.host.logs, [])
        data = self.panel.last_frames[0x35]
        self.assertEqual((data['x'], data['y'], data['yaw']), (15, 31, 999.0))

    def test_signed_mm_yaw_and_ring_identity(self):
        self.feed(0x35, struct.pack('<BBBBhhhBB', 255, 2, 0x21, 3, -123, 456, -1250, 2, 0))
        self.assertEqual(self.host.logs, [])
        self.assertEqual(self.panel.last_frames[0x35]['yaw'], -12.5)
        self.assertIn('圆环3', self.panel.data.text())

    def test_invisible_and_circle_are_still_recorded(self):
        self.feed(0x35, struct.pack('<BBBBhhhBB', 0, 1, 0x60, 0, 0, 0, 0, 1, 0))
        self.assertEqual(self.host.logs, [])
        self.assertIn('不可见', self.panel.data.text())
        self.assertIn('圆心', self.panel.data.text())

    def test_clipped_and_ambiguous_flags(self):
        self.feed(0x35, struct.pack('<BBBBhhhBB', 1, 3, 0x47, 2, 10, -5, 0, 5, 0))
        self.assertEqual(self.host.logs, [])
        self.assertIn('画面截断', self.panel.data.text())
        self.assertIn('同色多个', self.panel.data.text())

    def test_legacy_31_and_33_still_work(self):
        for code in (0x31, 0x33):
            self.feed(code, struct.pack('<hhHf', -10, 20, 3, 1.25))
            self.assertEqual(self.panel.last_frames[code]['slot'], 3)
        self.assertEqual(self.host.logs, [])

    def test_36_uses_ten_payload_bytes(self):
        self.feed(0x36, bytes([1, 2, 14, 16, 0, 0, 0, 0, 0, 0]))
        self.assertEqual(self.host.logs, [])

    def test_truncated_35_is_rejected_with_lengths(self):
        self.feed(0x35, bytes(10))
        self.assertEqual(len(self.panel.vision_rows), 0)
        self.assertIn('0x35载荷长度不符', self.host.logs[-1])
        self.assertIn('协议应为12字节', self.host.logs[-1])


if __name__ == '__main__':
    unittest.main(verbosity=2)
