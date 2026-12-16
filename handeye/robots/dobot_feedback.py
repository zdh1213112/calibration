"""Shared Nova 5 feedback thread and dashboard reply parsers for the Qt panels."""

import re

from PySide6.QtCore import QThread, Signal

from dobot_nova5.TCP_IP_Python_V4.dobot_api import DobotApiFeedBack

ROBOT_MODE_TEXT = {
    1: "INIT",
    2: "BRAKE_OPEN",
    3: "POWEROFF",
    4: "DISABLED",
    5: "ENABLE",
    6: "BACKDRIVE",
    7: "RUNNING",
    8: "SINGLE_MOVE",
    9: "ERROR",
    10: "PAUSE",
    11: "COLLISION",
}

POSE_AXES = ("X", "Y", "Z", "Rx", "Ry", "Rz")
JOINT_AXES = ("J1", "J2", "J3", "J4", "J5", "J6")


def ensure_tcp_mode(response: str) -> None:
    if "Not Tcp" in response:
        raise RuntimeError("机械臂当前不是 TCP/IP 控制模式")


def parse_error_id(response: str) -> int:
    ensure_tcp_mode(response)
    match = re.search(r"-?\d+", response)
    if not match:
        raise RuntimeError(f"无法解析返回值: {response!r}")
    return int(match.group(0))


def parse_braced_floats(response: str, expected: int = 6) -> list[float]:
    ensure_tcp_mode(response)
    match = re.search(r"\{([^}]*)\}", response)
    if match is None:
        raise RuntimeError(f"无法解析返回值: {response!r}")
    values = [float(item.strip()) for item in match.group(1).split(",") if item.strip()]
    if len(values) < expected:
        raise RuntimeError(f"返回字段不足: {response!r}")
    return values[:expected]


def parse_robot_mode(response: str) -> int:
    ensure_tcp_mode(response)
    numbers = [int(item) for item in re.findall(r"-?\d+", response)]
    if len(numbers) < 2:
        raise RuntimeError(f"无法解析 RobotMode 返回值: {response!r}")
    return numbers[1]


def validate_socket(client, port: int) -> None:
    sock = getattr(client, "socket_dobot", 0)
    if sock == 0:
        raise ConnectionError(f"无法连接端口 {port}")
    try:
        sock.getpeername()
    except OSError as exc:
        raise ConnectionError(f"端口 {port} 不可达") from exc


class FeedbackThread(QThread):
    feedback_updated = Signal(dict)
    message = Signal(str)

    def __init__(self, ip: str, port: int):
        super().__init__()
        self.ip = ip
        self.port = port
        self._running = True
        self._client = None

    def stop(self) -> None:
        self._running = False
        if self._client is not None:
            try:
                self._client.close()
            except Exception:
                pass
        self.wait(1500)

    def _connect_client(self) -> DobotApiFeedBack:
        client = DobotApiFeedBack(self.ip, self.port)
        validate_socket(client, self.port)
        self.message.emit(f"反馈端口已连接: {self.ip}:{self.port}")
        return client

    def run(self) -> None:
        while self._running:
            if self._client is None:
                try:
                    self._client = self._connect_client()
                except Exception as exc:
                    self.message.emit(f"反馈连接失败: {exc}")
                    self.msleep(800)
                    continue

            try:
                packet = self._client.feedBackData()
                if packet is None:
                    continue
                if hex(packet["TestValue"][0]) != "0x123456789abcdef":
                    continue
                self.feedback_updated.emit(
                    {
                        "robot_mode": int(packet["RobotMode"][0]),
                        "speed_scaling": float(packet["SpeedScaling"][0]),
                        "digital_inputs": int(packet["DigitalInputs"][0]),
                        "digital_outputs": int(packet["DigitalOutputs"][0]),
                        "tcp_pose": [
                            float(v) for v in packet["ToolVectorActual"][0].tolist()
                        ],
                        "joint_pose": [float(v) for v in packet["QActual"][0].tolist()],
                        "current_cmd_id": int(packet["CurrentCommandId"][0]),
                        "error_status": int(packet["ErrorStatus"][0]),
                    }
                )
            except Exception as exc:
                self.message.emit(f"反馈读取失败，准备重连: {exc}")
                try:
                    self._client.close()
                except Exception:
                    pass
                self._client = None
                self.msleep(500)
