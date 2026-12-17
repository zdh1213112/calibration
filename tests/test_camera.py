"""Test SDK configuration without contacting USB devices."""

import sys
import unittest
from unittest.mock import Mock, patch

from handeye.camera import Device, RealSense, list_devices


class CameraTests(unittest.TestCase):
    def setUp(self):
        self.rs = Mock()
        self.rs.camera_info.name = "model"
        self.rs.camera_info.serial_number = "serial"
        patcher = patch.dict(sys.modules, pyrealsense2=self.rs)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.device = Mock()
        self.device.get_info.side_effect = {
            "model": "D435",
            "serial": "0001",
        }.__getitem__
        self.rs.context.return_value.query_devices.return_value = [self.device]
        self.pipeline = self.rs.pipeline.return_value
        profile = self.pipeline.start.return_value
        profile.get_device.return_value = self.device
        self.stream = (
            profile.get_stream.return_value.as_video_stream_profile.return_value
        )
        self.stream.width.return_value = 1280
        self.stream.height.return_value = 720
        self.stream.fps.return_value = 30

    def test_unique_color_modes_only(self):
        color = Mock()
        color.stream_type.return_value = self.rs.stream.color
        color.format.return_value = self.rs.format.bgr8
        color.as_video_stream_profile.return_value = self.stream
        depth = Mock()
        depth.stream_type.return_value = self.rs.stream.depth
        rgb = Mock()
        rgb.stream_type.return_value = self.rs.stream.color
        rgb.format.return_value = self.rs.format.rgb8
        sensor = Mock()
        sensor.get_stream_profiles.return_value = [depth, color, rgb, color]
        self.device.query_sensors.return_value = [sensor]
        self.assertEqual(list_devices(), [Device("D435", "0001", ((1280, 720, 30),))])
        self.rs.pipeline.assert_not_called()

    def test_serial_binding(self):
        camera = RealSense(serial="0001")
        self.rs.config.return_value.enable_device.assert_called_once_with("0001")
        self.assertEqual(camera.mode, (1280, 720, 30))
        camera.close()
        self.pipeline.stop.assert_called_once()

    def test_incorrect_device_or_mode(self):
        for kwargs in (dict(serial="0002"), dict(serial="0001", fps=15)):
            with self.assertRaisesRegex(RuntimeError, "实际开流"):
                RealSense(**kwargs)
        self.assertEqual(self.pipeline.stop.call_count, 2)
