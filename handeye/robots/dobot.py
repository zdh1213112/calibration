import math
import re
from contextlib import contextmanager


def parse_pose(response):
    match = re.match(r"\s*(-?\d+)\s*,\s*\{([^}]*)\}", response)
    if not match or int(match[1]) != 0:
        raise RuntimeError(f"GetPose 失败，检查 TCP/IP 模式和返回码: {response!r}")
    values = [float(v) for v in match[2].split(",")]
    if len(values) < 6:
        raise ValueError("GetPose 位姿字段不足")
    return values[:3] + list(map(math.radians, values[3:6]))


@contextmanager
def dobot(address):
    from dobot_nova5.TCP_IP_Python_V4.dobot_api import DobotApiDashboard

    api = DobotApiDashboard(address, 29999)
    try:
        if not api.socket_dobot:
            raise ConnectionError(f"无法连接 {address}:29999")
        api.socket_dobot.getpeername()
        parse_pose(api.GetPose())
        yield lambda: parse_pose(api.GetPose())
    finally:
        api.close()
