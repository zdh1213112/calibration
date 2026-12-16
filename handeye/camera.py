"""RealSense color stream used for checkerboard PnP."""

import numpy as np


class RealSense:
    def __init__(self, width=1280, height=720, fps=30, serial=None):
        import pyrealsense2 as rs

        config = rs.config()
        if serial:
            config.enable_device(serial)
        config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        self.pipeline = rs.pipeline()
        profile = self.pipeline.start(config)
        try:
            self.intrinsics = (
                profile.get_stream(rs.stream.color)
                .as_video_stream_profile()
                .get_intrinsics()
            )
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
