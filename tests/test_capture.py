"""Offscreen Qt tests. No RealSense or robot hardware required."""

import os
import tempfile
import unittest
from importlib.util import find_spec
from types import SimpleNamespace
from unittest.mock import Mock, patch

import cv2
import numpy as np

from handeye.calibration import CalibrationCY
from handeye.camera import Device

MODE = (80, 60, 30)
A = Device("D435", "001", (MODE,))
B = Device("D455", "002", ((80, 60, 15), MODE))


def fake_camera(width, height, fps, *, serial):
    camera = Mock()
    camera.name = {"001": "D435", "002": "D455"}[serial]
    camera.serial = serial
    camera.mode = width, height, fps
    camera.intrinsics = SimpleNamespace(
        fx=120.0,
        fy=120.0,
        ppx=40.0,
        ppy=30.0,
        width=width,
        height=height,
        coeffs=[0] * 5,
    )
    camera.read.return_value = np.zeros((height, width, 3), dtype=np.uint8)
    return camera


@unittest.skipUnless(find_spec("PySide6"), "requires capture extra")
class CaptureTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        from handeye.capture import QApplication

        cls.app = QApplication.instance() or QApplication([])

    def start(self, devices, serial=None, mode=MODE):
        from handeye.capture import CaptureWindow

        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        scan = patch("handeye.capture.list_devices", return_value=devices)
        camera = patch("handeye.capture.RealSense", side_effect=fake_camera)
        self.scan = scan.start()
        self.camera = camera.start()
        self.addCleanup(scan.stop)
        self.addCleanup(camera.stop)
        self.pose = Mock(return_value=[1, 2, 3, 0, 0, 0])
        self.window = CaptureWindow(self.pose, root=tmp.name, mode=mode, serial=serial)
        self.addCleanup(self.window.close)
        self.panel = self.window.panel
        self.addCleanup(self.panel.shutdown)
        self.panel.timer.stop()
        self.finish()
        return self.panel

    def finish(self):
        for _ in range(3):
            if not self.panel.pending:
                return
            self.panel.pending[0].exception(timeout=2)
            self.panel.tick()
        self.fail("operation did not finish")

    def test_empty_then_refresh_and_snapshot(self):
        panel = self.start([])
        self.assertFalse(panel.save_button.isEnabled())
        self.assertIn("未检测到", panel.status.text())
        self.scan.return_value = [A]
        panel.refresh_button.click()
        self.finish()
        self.camera.assert_called_once_with(*MODE, serial="001")
        panel.camera.read.side_effect = [
            np.full((60, 80, 3), v, dtype=np.uint8) for v in (10, 20, 30)
        ]
        panel.tick()
        self.assertFalse(self.window.preview.pixmap().isNull())
        panel.save_button.click()
        self.finish()
        self.assertEqual(cv2.imread(str(panel.session.path / "0.png"))[0, 0, 0], 20)
        self.pose.side_effect = RuntimeError("offline")
        panel.save_button.click()
        self.finish()
        self.assertIn("offline", panel.status.text())
        self.assertEqual(panel.session.count, 1)

    def test_select_and_switch(self):
        panel = self.start([A, B])
        self.camera.assert_not_called()
        self.assertFalse(panel.toggle.isEnabled())
        panel.devices.setCurrentIndex(2)
        self.assertEqual(panel.modes.count(), 2)
        panel.modes.setCurrentIndex(0)
        panel.toggle.click()
        self.finish()
        self.camera.assert_called_once_with(80, 60, 15, serial="002")
        previous = panel.session.path
        cal = CalibrationCY(previous, "eye_in_hand")
        cal.load_camera_intrinsics()
        self.assertEqual(
            cal.camera_info,
            dict(camera_serial="002", camera_model="D455", width=80, height=60, fps=15),
        )
        old = panel.camera
        panel.toggle.click()
        self.finish()
        old.close.assert_called_once()
        panel.devices.setCurrentIndex(1)
        self.assertFalse(panel.toggle.isEnabled())
        panel.modes.setCurrentIndex(0)
        panel.toggle.click()
        self.finish()
        self.assertNotEqual(panel.session.path, previous)
        self.assertEqual(panel.camera.serial, "001")

    def test_disconnect_does_not_switch(self):
        panel = self.start([A, B], serial="002")
        self.assertEqual(panel.camera.serial, "002")
        panel.camera.read.return_value = None
        panel.last_frame -= 5
        panel.tick()
        self.finish()
        self.assertFalse(panel.save_button.isEnabled())
        self.scan.return_value = [A]
        panel.refresh_button.click()
        self.finish()
        self.assertIn("未找到 SN 002", panel.status.text())
        self.assertIsNone(panel.camera)
        self.scan.return_value = [B]
        panel.refresh_button.click()
        self.finish()
        self.assertEqual(panel.camera.serial, "002")

    def test_unsupported_and_busy(self):
        panel = self.start([A], mode=(1920, 1080, 30))
        self.camera.assert_not_called()
        self.assertFalse(panel.toggle.isEnabled())
        panel.modes.setCurrentIndex(0)
        self.camera.side_effect = RuntimeError("busy")
        panel.toggle.click()
        self.finish()
        self.assertIn("busy", panel.status.text())
        self.assertTrue(panel.refresh_button.isEnabled())
        self.assertFalse(panel.save_button.isEnabled())

    def test_advisories_never_filter_saved_images(self):
        from handeye.records import read_capture

        panel = self.start([A])
        w = self.window
        w.timer.stop()
        w.tool.setCurrentIndex(1)
        w.rotation.setCurrentIndex(1)
        w.center.setChecked(True)
        self.pose.return_value = [1, 2, 3, 0, 0, np.pi / 2]
        w.show_pose([10, 20, 30, 0, 0, 0])
        w.show_pose(self.pose.return_value)
        self.assertIn("变化", w.motion.text())
        self.assertIn("90.00°", w.pose.text())
        panel.tick()
        self.assertGreater(w.preview.pixmap().height(), w.preview.pixmap().width())
        for i in range(2):
            panel.save_button.click()
            self.finish()
            w.analysis[i].result(timeout=3)
            w.poll()
            w.show_pose(self.pose.return_value)
            self.assertIn("接近", w.motion.text())
            self.assertIn("未识别", w.history.item(i).text())
            self.assertFalse(cv2.imread(str(panel.session.path / f"{i}.png")).any())
        folder = panel.session.path
        w.undo()
        record = read_capture(folder)
        self.assertEqual(record["mode"], "eye_in_hand")
        self.assertEqual(record["tool_note"], "Tool 0")
        self.assertEqual(record["samples"][0]["pose"][-1], np.pi / 2)
        self.assertEqual(record["excluded"], [1])
        self.assertTrue((folder / "1.png").exists())
        self.assertEqual(len((folder / "xarm_data.txt").read_text().splitlines()), 2)
        w.undo()
        self.assertFalse(w.solve.isEnabled())
        w.omit.click()
        self.assertTrue(w.solve.isEnabled())
        w.history.setCurrentRow(1)
        w.omit.click()
        self.assertEqual(read_capture(folder)["excluded"], [])
        w.solve.click()
        self.assertIsInstance(w.solving.exception(timeout=3), ValueError)
        w.poll()
        self.assertIn("至少需要", w.notice.text())
        self.assertTrue(panel.save_button.isEnabled())

    def test_reconnect_clears_history_and_pending_detection(self):
        panel = self.start([A])
        panel.save_button.click()
        self.finish()
        old = panel.session.path
        panel.toggle.click()
        self.finish()
        panel.toggle.click()
        self.finish()
        self.assertNotEqual(panel.session.path, old)
        self.assertEqual(self.window.history.count(), 0)
        self.assertEqual(self.window.analysis, {})
        self.assertTrue(self.window.settings.isEnabled())
        self.assertTrue((old / "capture.json").exists())

    def test_close_during_snapshot_keeps_settings(self):
        from handeye.records import read_capture

        panel = self.start([A])
        folder = panel.session.path
        self.window.mode.setCurrentIndex(1)
        self.window.square.setValue(17.5)
        panel.save_button.click()
        panel.shutdown()
        self.assertEqual(read_capture(folder)["board"], [11, 8, 17.5])
        self.assertEqual(read_capture(folder)["mode"], "eye_to_hand")
