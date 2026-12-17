"""Test the read-only Elite adapter without a controller or a native dependency."""

import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from scipy.spatial.transform import Rotation

from handeye.calibration import CalibrationCY
from handeye.robots import ROBOTS
from handeye.robots.elite_cs66 import OUTPUT_RECIPE, read_tcp, tcp_pose_mm


class EliteTests(unittest.TestCase):
    def setUp(self):
        self.stream = Mock()
        self.stream.connect.return_value = True
        self.stream.isConnected.return_value = True
        self.factory = Mock(return_value=self.stream)
        sdk = SimpleNamespace(RtsiIOInterface=self.factory)
        modules = patch.dict(sys.modules, libpyelite=sdk)
        modules.start()
        self.addCleanup(modules.stop)

    def test_read_only_and_rpy(self):
        self.stream.getTimestamp.side_effect = [1, 1, 2, 3, 4, 4]
        self.stream.getActualTCPPose.side_effect = [
            [0] * 6,
            [0.31, -0.22, 0.6, 0.5, -0.3, 1.2],
        ]
        with ROBOTS["elite-cs66"]("192.0.2.1") as read_pose:
            pose = read_pose()
        self.factory.assert_called_once_with(str(OUTPUT_RECIPE), "", 250.0)
        self.assertIn("actual_TCP_pose", OUTPUT_RECIPE.read_text().splitlines())
        self.stream.connect.assert_called_once_with("192.0.2.1")
        self.stream.disconnect.assert_called_once()
        np.testing.assert_allclose(pose, [310, -220, 600, 0.5, -0.3, 1.2])
        matrix = CalibrationCY.build_end_to_base_matrix(pose)
        expected = Rotation.from_euler("ZYX", [1.2, -0.3, 0.5]).as_matrix()
        np.testing.assert_allclose(matrix[:3, :3], expected)

    def test_connect_failure(self):
        self.stream.connect.return_value = False
        with self.assertRaises(ConnectionError), ROBOTS["elite-cs66"]("192.0.2.1"):
            self.fail("connection was rejected")
        self.stream.disconnect.assert_called_once()

    def test_lost_connection(self):
        self.stream.isConnected.return_value = False
        with (
            self.assertRaises(ConnectionError),
            ROBOTS["elite-cs66"]("192.0.2.1") as read_pose,
        ):
            read_pose()
        self.stream.disconnect.assert_called_once()

    def test_stale_feedback(self):
        self.stream.getTimestamp.return_value = 2.0
        with self.assertRaises(TimeoutError):
            read_tcp(self.stream, timeout=0.01)
        self.stream.getActualTCPPose.assert_not_called()

    def test_invalid_pose(self):
        for pose in ([0] * 5, [0] * 7, [np.nan] * 6, [np.inf] * 6):
            with self.assertRaises(ValueError):
                tcp_pose_mm(pose)
