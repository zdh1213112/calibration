"""Enumerate RealSense RGB devices without starting a stream."""

from dataclasses import dataclass

import numpy as np

Mode = tuple[int, int, int]
DEFAULT_MODE = (1280, 720, 30)


@dataclass(frozen=True)
class Device:
    name: str
    serial: str
    modes: tuple[Mode, ...]


def mode_text(mode):
    width, height, fps = mode
    return f"{width} × {height} · {fps} fps"


def list_devices():
    import pyrealsense2 as rs

    context = rs.context()
    devices = []
    for device in context.query_devices():
        serial = device.get_info(rs.camera_info.serial_number)
        name = device.get_info(rs.camera_info.name)
        modes = set()
        for sensor in device.query_sensors():
            for profile in sensor.get_stream_profiles():
                if (
                    profile.stream_type() != rs.stream.color
                    or profile.format() != rs.format.bgr8
                ):
                    continue
                video = profile.as_video_stream_profile()
                modes.add((video.width(), video.height(), video.fps()))
        devices.append(Device(name, serial, tuple(sorted(modes))))
    return sorted(devices, key=lambda device: device.serial)


class RealSense:
    def __init__(self, width=1280, height=720, fps=30, *, serial):
        import pyrealsense2 as rs

        if not serial:
            raise ValueError("请先选择相机序列号")
        config = rs.config()
        config.enable_device(serial)
        config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        self.pipeline = rs.pipeline()
        profile = self.pipeline.start(config)
        try:
            device = profile.get_device()
            self.name = device.get_info(rs.camera_info.name)
            self.serial = device.get_info(rs.camera_info.serial_number)
            stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
            self.mode = stream.width(), stream.height(), stream.fps()
            if self.serial != serial or self.mode != (width, height, fps):
                raise RuntimeError("实际开流设备或模式与选择不一致")
            self.intrinsics = stream.get_intrinsics()
        except Exception:
            self.close()
            raise

    def read(self, *, wait=True):
        frames = (
            self.pipeline.wait_for_frames(2000)
            if wait
            else self.pipeline.poll_for_frames()
        )
        if not frames and not wait:
            return None
        frame = frames.get_color_frame()
        if not frame:
            raise RuntimeError("未获取到 RealSense 彩色帧")
        return np.asanyarray(frame.get_data()).copy()

    def close(self):
        self.pipeline.stop()
