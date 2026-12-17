"""Read the active Elite CS66 TCP in the robot base frame via RTSI only."""

import math
import time
from contextlib import contextmanager
from pathlib import Path

OUTPUT_RECIPE = Path(__file__).with_name("elite_cs66_output.txt")
FREQUENCY_HZ = 250.0


def tcp_pose_mm(raw):
    """Controller feedback is XYZ in metres followed by roll, pitch, yaw in rad."""
    pose = [float(value) for value in raw]
    if len(pose) != 6 or not all(map(math.isfinite, pose)):
        raise ValueError("Elite CS66 返回的 TCP 位姿无效")
    # Both RTSI and our solver use Rz(yaw) @ Ry(pitch) @ Rx(roll).
    return [v * 1000.0 for v in pose[:3]] + pose[3:]


def read_tcp(stream, timeout=0.5):
    # The native receiver updates a cache. Require a new packet after the
    # snapshot request, and retry if it changes while reading the pose.
    deadline = time.monotonic() + timeout
    initial = stream.getTimestamp()
    while time.monotonic() < deadline:
        if not stream.isConnected():
            raise ConnectionError("Elite CS66 RTSI 已断开，请重新连接")
        stamp = stream.getTimestamp()
        if math.isfinite(stamp) and stamp > max(initial, 0):
            raw = stream.getActualTCPPose()
            if stream.getTimestamp() == stamp and stream.isConnected():
                return tcp_pose_mm(raw)
        time.sleep(0.001)
    raise TimeoutError("Elite CS66 没有新的有效 RTSI 位姿，已取消本次读取")


@contextmanager
def elite_cs66(address):
    try:
        from libpyelite import RtsiIOInterface
    except ImportError as exc:
        raise RuntimeError(
            "无法加载 libpyelite。请按 README 的 CS66 说明安装 SDK，"
            f"并检查 ROS 与 Pinocchio 动态库冲突。原始错误：{exc}"
        ) from exc

    # Empty input path disables input register subscriptions in the Elite SDK.
    stream = RtsiIOInterface(str(OUTPUT_RECIPE), "", FREQUENCY_HZ)
    try:
        if not stream.connect(address):
            raise ConnectionError(f"无法连接 Elite CS66 RTSI {address}:30004")
        yield lambda: read_tcp(stream)
    finally:
        stream.disconnect()
