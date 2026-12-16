"""Optional GUI smoke test with no network or RealSense device."""

import os
import tempfile
import unittest
from importlib.util import find_spec
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np

from handeye.session import Session


@unittest.skipUnless(find_spec("PySide6"), "requires capture extra")
class CaptureTests(unittest.TestCase):
    def test_preview_and_fresh_snapshot(self):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        import cv2

        from handeye.capture import CaptureWindow, QApplication

        app = QApplication.instance() or QApplication([])
        camera = Mock()
        camera.read.side_effect = [
            np.full((60, 80, 3), v, dtype=np.uint8) for v in (10, 20, 30)
        ]
        intr = SimpleNamespace(
            fx=120.0, fy=120.0, ppx=40.0, ppy=30.0, width=80, height=60, coeffs=[0] * 5
        )
        with tempfile.TemporaryDirectory() as tmp:
            session = Session(intr, tmp)
            read_pose = Mock(side_effect=[[1, 2, 3, 0, 0, 0], RuntimeError("offline")])
            window = CaptureWindow(camera, read_pose, session)
            window.refresh()
            self.assertFalse(window.preview.pixmap().isNull())
            window.save()
            self.assertEqual(cv2.imread(str(session.path / "0.png"))[0, 0, 0], 20)
            window.save()
            self.assertIn("offline", window.status.text())
            self.assertEqual(session.count, 1)
            window.close()
            app.processEvents()
