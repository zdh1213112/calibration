import re
import sys
import time

from PySide6.QtCore import QThread, Signal
from PySide6.QtWidgets import (
    QApplication,
    QDoubleSpinBox,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QPlainTextEdit,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from dobot_nova5.TCP_IP_Python_V4.dobot_api import DobotApiDashboard, DobotApiFeedBack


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
                        "tcp_pose": [float(v) for v in packet["ToolVectorActual"][0].tolist()],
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


class DobotTcpQtWindow(QMainWindow):
    def __init__(self, robot_ip: str = "192.168.5.102"):
        super().__init__()
        self.setWindowTitle("Dobot Nova 5 TCP Qt 控制器")
        self.resize(1280, 900)

        self.dashboard = None
        self.feedback_thread = None
        self.connected = False
        self.current_robot_mode = None
        self.current_tcp_pose = [0.0] * 6
        self.current_joint_pose = [0.0] * 6

        self.pose_display_edits = {}
        self.joint_display_edits = {}
        self.target_spinboxes = {}
        self.jog_buttons = []
        self.command_buttons = []

        self.ip_edit = QLineEdit(robot_ip)
        self.dashboard_port_spin = QSpinBox()
        self.feedback_port_spin = QSpinBox()
        self.speed_factor_spin = QSpinBox()
        self.user_index_spin = QSpinBox()
        self.tool_index_spin = QSpinBox()
        self.coord_type_edit = QLineEdit("user")
        self.mode_label = QLabel("-")
        self.speed_label = QLabel("-")
        self.di_label = QLabel("-")
        self.do_label = QLabel("-")
        self.enable_button = QPushButton("使能")
        self.drag_button = QPushButton("进入拖拽")
        self.connect_button = QPushButton("连接")
        self.log_edit = QPlainTextEdit()

        self._build_ui()
        self._bind_signals()
        self._set_connected_state(False)
        self.append_log("启动完成。请确认 Nova 5 已切到 TCP/IP 控制模式。")

    def _build_ui(self) -> None:
        central = QWidget(self)
        root_layout = QVBoxLayout(central)
        self.setCentralWidget(central)

        root_layout.addWidget(self._build_connection_box())
        root_layout.addWidget(self._build_command_box())

        middle_layout = QHBoxLayout()
        middle_layout.addWidget(self._build_feedback_box(), 1)
        middle_layout.addWidget(self._build_jog_box(), 1)
        root_layout.addLayout(middle_layout, 1)

        bottom_layout = QHBoxLayout()
        bottom_layout.addWidget(self._build_target_box(), 1)
        bottom_layout.addWidget(self._build_log_box(), 1)
        root_layout.addLayout(bottom_layout, 1)

    def _build_connection_box(self) -> QGroupBox:
        box = QGroupBox("连接")
        layout = QGridLayout(box)

        self.dashboard_port_spin.setRange(1, 65535)
        self.dashboard_port_spin.setValue(29999)
        self.feedback_port_spin.setRange(1, 65535)
        self.feedback_port_spin.setValue(30004)
        self.speed_factor_spin.setRange(1, 100)
        self.speed_factor_spin.setValue(50)
        self.user_index_spin.setRange(0, 9)
        self.tool_index_spin.setRange(0, 9)
        self.coord_type_edit.setReadOnly(True)
        self.coord_type_edit.setText("user")

        layout.addWidget(QLabel("机械臂 IP"), 0, 0)
        layout.addWidget(self.ip_edit, 0, 1)
        layout.addWidget(QLabel("Dashboard"), 0, 2)
        layout.addWidget(self.dashboard_port_spin, 0, 3)
        layout.addWidget(QLabel("Feedback"), 0, 4)
        layout.addWidget(self.feedback_port_spin, 0, 5)
        layout.addWidget(self.connect_button, 0, 6)

        layout.addWidget(QLabel("全局速度 %"), 1, 0)
        layout.addWidget(self.speed_factor_spin, 1, 1)
        layout.addWidget(QLabel("User"), 1, 2)
        layout.addWidget(self.user_index_spin, 1, 3)
        layout.addWidget(QLabel("Tool"), 1, 4)
        layout.addWidget(self.tool_index_spin, 1, 5)

        self.user_coord_button = QPushButton("点动坐标: User")
        self.tool_coord_button = QPushButton("点动坐标: Tool")
        layout.addWidget(self.user_coord_button, 1, 6)
        layout.addWidget(self.tool_coord_button, 1, 7)

        return box

    def _build_command_box(self) -> QGroupBox:
        box = QGroupBox("基础控制")
        layout = QGridLayout(box)

        self.power_button = QPushButton("上电")
        self.clear_error_button = QPushButton("清错")
        self.reset_button = QPushButton("复位")
        self.stop_button = QPushButton("停止")
        self.pause_button = QPushButton("暂停")
        self.continue_button = QPushButton("继续")
        self.read_pose_button = QPushButton("读取当前姿态")
        self.sync_target_button = QPushButton("当前值写入目标")
        self.apply_speed_button = QPushButton("下发速度")

        buttons = [
            self.power_button,
            self.enable_button,
            self.clear_error_button,
            self.reset_button,
            self.stop_button,
            self.pause_button,
            self.continue_button,
            self.drag_button,
            self.read_pose_button,
            self.sync_target_button,
            self.apply_speed_button,
        ]
        self.command_buttons.extend(buttons)

        layout.addWidget(self.power_button, 0, 0)
        layout.addWidget(self.enable_button, 0, 1)
        layout.addWidget(self.clear_error_button, 0, 2)
        layout.addWidget(self.reset_button, 0, 3)
        layout.addWidget(self.stop_button, 0, 4)
        layout.addWidget(self.pause_button, 0, 5)
        layout.addWidget(self.continue_button, 0, 6)
        layout.addWidget(self.drag_button, 0, 7)
        layout.addWidget(self.read_pose_button, 1, 0)
        layout.addWidget(self.sync_target_button, 1, 1)
        layout.addWidget(self.apply_speed_button, 1, 2)
        layout.addWidget(QLabel("当前模式"), 1, 4)
        layout.addWidget(self.mode_label, 1, 5)
        layout.addWidget(QLabel("当前速度 %"), 1, 6)
        layout.addWidget(self.speed_label, 1, 7)

        return box

    def _build_feedback_box(self) -> QGroupBox:
        box = QGroupBox("实时反馈")
        layout = QVBoxLayout(box)

        summary = QGridLayout()
        summary.addWidget(QLabel("数字输入"), 0, 0)
        summary.addWidget(self.di_label, 0, 1)
        summary.addWidget(QLabel("数字输出"), 1, 0)
        summary.addWidget(self.do_label, 1, 1)
        layout.addLayout(summary)

        pose_box = QGroupBox("TCP 位姿")
        pose_form = QFormLayout(pose_box)
        for axis in POSE_AXES:
            edit = QLineEdit("0.000")
            edit.setReadOnly(True)
            self.pose_display_edits[axis] = edit
            pose_form.addRow(axis, edit)

        joint_box = QGroupBox("关节角")
        joint_form = QFormLayout(joint_box)
        for axis in JOINT_AXES:
            edit = QLineEdit("0.000")
            edit.setReadOnly(True)
            self.joint_display_edits[axis] = edit
            joint_form.addRow(axis, edit)

        two_cols = QHBoxLayout()
        two_cols.addWidget(pose_box)
        two_cols.addWidget(joint_box)
        layout.addLayout(two_cols)
        return box

    def _build_jog_box(self) -> QGroupBox:
        box = QGroupBox("XYZRxRyRz 点动控制")
        layout = QGridLayout(box)

        note = QLabel("按下开始点动，松开立即停止。X/Y/Z 单位 mm，Rx/Ry/Rz 单位 deg。")
        note.setWordWrap(True)
        layout.addWidget(note, 0, 0, 1, 4)
        layout.addWidget(QLabel("当前点动坐标系"), 1, 0)
        layout.addWidget(self.coord_type_edit, 1, 1)
        layout.addWidget(QLabel("User/Tool 索引来自上方设置"), 1, 2, 1, 2)

        for row, axis in enumerate(POSE_AXES, start=2):
            minus_btn = QPushButton(f"{axis}-")
            plus_btn = QPushButton(f"{axis}+")
            self.jog_buttons.extend([minus_btn, plus_btn])
            minus_btn.pressed.connect(lambda a=f"{axis}-": self.start_jog(a))
            minus_btn.released.connect(self.stop_jog)
            plus_btn.pressed.connect(lambda a=f"{axis}+": self.start_jog(a))
            plus_btn.released.connect(self.stop_jog)
            layout.addWidget(QLabel(axis), row, 0)
            layout.addWidget(minus_btn, row, 1)
            layout.addWidget(plus_btn, row, 2)
            layout.addWidget(QLabel("连续点动"), row, 3)

        return box

    def _build_target_box(self) -> QGroupBox:
        box = QGroupBox("绝对位姿移动")
        layout = QGridLayout(box)

        for row, axis in enumerate(POSE_AXES):
            spin = QDoubleSpinBox()
            spin.setDecimals(3)
            spin.setRange(-9999.0, 9999.0)
            spin.setSingleStep(1.0 if row < 3 else 0.5)
            self.target_spinboxes[axis] = spin
            layout.addWidget(QLabel(axis), row, 0)
            layout.addWidget(spin, row, 1)

        self.movj_button = QPushButton("MovJ 到目标位姿")
        self.movl_button = QPushButton("MovL 到目标位姿")
        self.command_buttons.extend([self.movj_button, self.movl_button])
        layout.addWidget(self.movj_button, 6, 0, 1, 2)
        layout.addWidget(self.movl_button, 7, 0, 1, 2)
        return box

    def _build_log_box(self) -> QGroupBox:
        box = QGroupBox("日志")
        layout = QVBoxLayout(box)
        self.log_edit.setReadOnly(True)
        layout.addWidget(self.log_edit)
        return box

    def _bind_signals(self) -> None:
        self.connect_button.clicked.connect(self.toggle_connection)
        self.user_coord_button.clicked.connect(lambda: self.set_coord_type("user"))
        self.tool_coord_button.clicked.connect(lambda: self.set_coord_type("tool"))
        self.power_button.clicked.connect(self.power_on)
        self.enable_button.clicked.connect(self.toggle_enable)
        self.clear_error_button.clicked.connect(self.clear_error)
        self.reset_button.clicked.connect(self.reset_robot)
        self.stop_button.clicked.connect(self.stop_motion)
        self.pause_button.clicked.connect(self.pause_motion)
        self.continue_button.clicked.connect(self.continue_motion)
        self.drag_button.clicked.connect(self.toggle_drag)
        self.read_pose_button.clicked.connect(self.read_current_pose)
        self.sync_target_button.clicked.connect(self.sync_current_to_target)
        self.apply_speed_button.clicked.connect(self.apply_speed_factor)
        self.movj_button.clicked.connect(self.move_to_target_j)
        self.movl_button.clicked.connect(self.move_to_target_l)

    def append_log(self, text: str) -> None:
        stamp = time.strftime("%H:%M:%S")
        self.log_edit.appendPlainText(f"[{stamp}] {text}")

    def show_warning(self, text: str) -> None:
        self.append_log(text)
        QMessageBox.warning(self, "提示", text)

    def _set_connected_state(self, connected: bool) -> None:
        self.connected = connected
        self.connect_button.setText("断开" if connected else "连接")
        for button in self.command_buttons + self.jog_buttons:
            button.setEnabled(connected)
        self.user_coord_button.setEnabled(connected)
        self.tool_coord_button.setEnabled(connected)

    def set_coord_type(self, coord: str) -> None:
        self.coord_type_edit.setText(coord)
        self.append_log(f"点动坐标系切换为 {coord}")

    def current_coord_type_value(self) -> int:
        return 2 if self.coord_type_edit.text().strip().lower() == "tool" else 1

    def call_dashboard(self, command_name: str, func) -> str | None:
        if not self.connected or self.dashboard is None:
            self.show_warning("尚未连接机械臂")
            return None
        try:
            response = func()
            self.append_log(f"{command_name}: {response.strip()}")
            return response
        except Exception as exc:
            self.show_warning(f"{command_name} 失败: {exc}")
            return None

    def toggle_connection(self) -> None:
        if self.connected:
            self.disconnect_robot()
        else:
            self.connect_robot()

    def connect_robot(self) -> None:
        ip = self.ip_edit.text().strip()
        dash_port = self.dashboard_port_spin.value()
        feed_port = self.feedback_port_spin.value()
        dashboard = None

        try:
            dashboard = DobotApiDashboard(ip, dash_port)
            validate_socket(dashboard, dash_port)
            robot_mode_resp = dashboard.RobotMode()
            mode = parse_robot_mode(robot_mode_resp)
        except Exception as exc:
            self.show_warning(f"连接失败: {exc}")
            try:
                dashboard.close()
            except Exception:
                pass
            return

        self.dashboard = dashboard
        self.feedback_thread = FeedbackThread(ip, feed_port)
        self.feedback_thread.feedback_updated.connect(self.handle_feedback)
        self.feedback_thread.message.connect(self.append_log)
        self.feedback_thread.start()

        self._set_connected_state(True)
        self.append_log(f"Dashboard 已连接: {ip}:{dash_port}")
        self.update_mode(mode)
        self.read_current_pose()

    def disconnect_robot(self) -> None:
        self.stop_jog()
        if self.feedback_thread is not None:
            self.feedback_thread.stop()
            self.feedback_thread = None
        if self.dashboard is not None:
            try:
                self.dashboard.close()
            except Exception:
                pass
            self.dashboard = None
        self._set_connected_state(False)
        self.mode_label.setText("-")
        self.append_log("已断开机械臂连接")

    def power_on(self) -> None:
        self.call_dashboard("PowerOn", lambda: self.dashboard.PowerOn())

    def toggle_enable(self) -> None:
        if self.current_robot_mode in {5, 6, 7, 8, 10, 11}:
            resp = self.call_dashboard("DisableRobot", lambda: self.dashboard.DisableRobot())
        else:
            resp = self.call_dashboard("EnableRobot", lambda: self.dashboard.EnableRobot())
        if resp is not None:
            self.read_robot_mode()

    def clear_error(self) -> None:
        resp = self.call_dashboard("ClearError", lambda: self.dashboard.ClearError())
        if resp is not None:
            self.read_robot_mode()

    def reset_robot(self) -> None:
        resp = self.call_dashboard("ResetRobot", lambda: self.dashboard.ResetRobot())
        if resp is not None:
            self.read_robot_mode()

    def stop_motion(self) -> None:
        self.stop_jog()
        self.call_dashboard("Stop", lambda: self.dashboard.Stop())

    def pause_motion(self) -> None:
        self.call_dashboard("Pause", lambda: self.dashboard.Pause())

    def continue_motion(self) -> None:
        self.call_dashboard("Continue", lambda: self.dashboard.Continue())

    def toggle_drag(self) -> None:
        if self.current_robot_mode == 6:
            resp = self.call_dashboard("StopDrag", lambda: self.dashboard.StopDrag())
        else:
            resp = self.call_dashboard("StartDrag", lambda: self.dashboard.StartDrag())
        if resp is not None:
            self.read_robot_mode()

    def apply_speed_factor(self) -> None:
        speed = self.speed_factor_spin.value()
        self.call_dashboard("SpeedFactor", lambda: self.dashboard.SpeedFactor(speed))

    def start_jog(self, axis: str) -> None:
        if not self.connected:
            return
        coord_type = self.current_coord_type_value()
        user_index = self.user_index_spin.value()
        tool_index = self.tool_index_spin.value()
        response = self.call_dashboard(
            f"MoveJog({axis})",
            lambda: self.dashboard.MoveJog(axis, coordtype=coord_type, user=user_index, tool=tool_index),
        )
        if response is not None and parse_error_id(response) != 0:
            self.show_warning(f"点动失败: {response.strip()}")

    def stop_jog(self) -> None:
        if not self.connected or self.dashboard is None:
            return
        try:
            response = self.dashboard.MoveJog("")
            self.append_log(f"MoveJog(stop): {response.strip()}")
        except Exception as exc:
            self.append_log(f"MoveJog(stop) 失败: {exc}")

    def read_current_pose(self) -> None:
        pose_resp = self.call_dashboard("GetPose", lambda: self.dashboard.GetPose())
        joint_resp = self.call_dashboard("GetAngle", lambda: self.dashboard.GetAngle())
        if pose_resp is None or joint_resp is None:
            return
        try:
            self.current_tcp_pose = parse_braced_floats(pose_resp)
            self.current_joint_pose = parse_braced_floats(joint_resp)
        except Exception as exc:
            self.show_warning(str(exc))
            return
        self.refresh_feedback_display()
        self.read_robot_mode()

    def read_robot_mode(self) -> None:
        response = self.call_dashboard("RobotMode", lambda: self.dashboard.RobotMode())
        if response is None:
            return
        try:
            mode = parse_robot_mode(response)
        except Exception as exc:
            self.show_warning(str(exc))
            return
        self.update_mode(mode)

    def update_mode(self, mode: int) -> None:
        self.current_robot_mode = mode
        self.mode_label.setText(f"{mode} / {ROBOT_MODE_TEXT.get(mode, 'UNKNOWN')}")
        self.enable_button.setText("下使能" if mode in {5, 6, 7, 8, 10, 11} else "使能")
        self.drag_button.setText("退出拖拽" if mode == 6 else "进入拖拽")

    def handle_feedback(self, data: dict) -> None:
        self.current_tcp_pose = data["tcp_pose"]
        self.current_joint_pose = data["joint_pose"]
        self.speed_label.setText(f"{data['speed_scaling']:.1f}")
        self.di_label.setText(bin(data["digital_inputs"])[2:].rjust(64, "0"))
        self.do_label.setText(bin(data["digital_outputs"])[2:].rjust(64, "0"))
        self.update_mode(data["robot_mode"])
        self.refresh_feedback_display()

    def refresh_feedback_display(self) -> None:
        for axis, value in zip(POSE_AXES, self.current_tcp_pose):
            self.pose_display_edits[axis].setText(f"{value:.3f}")
        for axis, value in zip(JOINT_AXES, self.current_joint_pose):
            self.joint_display_edits[axis].setText(f"{value:.3f}")

    def sync_current_to_target(self) -> None:
        for axis, value in zip(POSE_AXES, self.current_tcp_pose):
            self.target_spinboxes[axis].setValue(value)
        self.append_log("已将当前 TCP 位姿写入目标值")

    def move_to_target_j(self) -> None:
        target = [self.target_spinboxes[axis].value() for axis in POSE_AXES]
        user_index = self.user_index_spin.value()
        tool_index = self.tool_index_spin.value()
        response = self.call_dashboard(
            "MovJ",
            lambda: self.dashboard.MovJ(*target, 0, user=user_index, tool=tool_index),
        )
        if response is not None and parse_error_id(response) != 0:
            self.show_warning(f"MovJ 下发失败: {response.strip()}")

    def move_to_target_l(self) -> None:
        target = [self.target_spinboxes[axis].value() for axis in POSE_AXES]
        user_index = self.user_index_spin.value()
        tool_index = self.tool_index_spin.value()
        response = self.call_dashboard(
            "MovL",
            lambda: self.dashboard.MovL(*target, 0, user=user_index, tool=tool_index),
        )
        if response is not None and parse_error_id(response) != 0:
            self.show_warning(f"MovL 下发失败: {response.strip()}")

    def closeEvent(self, event) -> None:
        self.disconnect_robot()
        super().closeEvent(event)


def main() -> int:
    robot_ip = sys.argv[1] if len(sys.argv) > 1 else "192.168.5.102"
    app = QApplication(sys.argv)
    window = DobotTcpQtWindow(robot_ip=robot_ip)
    window.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
