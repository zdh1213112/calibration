"""Nova 5 专用控制面板。只读采集请使用 handeye capture。"""

import sys
import threading as th
from pathlib import Path

from PySide6 import QtCore, QtGui, QtUiTools
from PySide6.QtCore import QTimer
from PySide6.QtGui import QImage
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
    QPushButton,
    QScrollArea,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from dobot_nova5.TCP_IP_Python_V4.dobot_api import DobotApiDashboard
from handeye.camera import RealSense
from handeye.robots.dobot import parse_pose
from handeye.robots.dobot_feedback import (
    JOINT_AXES,
    POSE_AXES,
    ROBOT_MODE_TEXT,
    FeedbackThread,
    ensure_tcp_mode,
    parse_braced_floats,
    parse_error_id,
    parse_robot_mode,
    validate_socket,
)
from handeye.session import Session


class QtCY(QMainWindow):
    textWritten = QtCore.Signal(str)

    def __init__(self, robot_ip="192.168.5.102"):
        super().__init__()
        self.robot_ip = robot_ip
        self.dashboard_port = 29999
        self.feedback_port = 30004
        self.start_cam = False
        self.saving = th.Lock()
        self.current_robot_mode = None
        self.current_tcp_pose = [0.0] * 6
        self.current_joint_pose = [0.0] * 6
        self.coord_type = "user"
        self.feedback_thread = None
        self.camera_timer = None

        self.pose_display_edits = {}
        self.joint_display_edits = {}
        self.target_spinboxes = {}
        self.jog_buttons = []

        self.robot_init()
        self.camera = RealSense()
        self.session = Session(self.camera.intrinsics)
        self.qt_init()
        print(f"采集目录 {self.session.path}")
        self.control_init()
        self.start_feedback()

    def qt_init(self):
        self.ui = QtUiTools.QUiLoader().load(
            str(Path(__file__).resolve().parent / "model/calib_franka.ui")
        )
        self.ui.resize(1580, 900)
        self.ui.pushButton.clicked.connect(lambda: self.button_multi(msg="open_cam"))
        self.ui.pushButton_2.clicked.connect(lambda: self.button_multi(msg="save_data"))
        self.camera_timer = QTimer(self.ui)
        self.camera_timer.setInterval(33)
        self.camera_timer.timeout.connect(self.update_camera_frame)

        self.textWritten.connect(self.outputWritten)
        sys.stdout = self
        sys.stderr = self
        print("终端信息显示中")

    def control_init(self):
        central_layout = self.ui.centralwidget.layout()
        bottom_layout = central_layout.itemAt(1).layout()
        bottom_layout.setStretch(0, 0)
        bottom_layout.setStretch(1, 1)

        self.control_scroll = QScrollArea()
        self.control_scroll.setWidgetResizable(True)
        self.control_panel = QWidget()
        self.control_layout = QVBoxLayout(self.control_panel)
        self.control_layout.setContentsMargins(6, 6, 6, 6)
        self.control_layout.setSpacing(8)

        self._build_status_group()
        self._build_command_group()
        self._build_feedback_group()
        self._build_jog_group()
        self._build_target_group()
        self.control_layout.addStretch(1)

        self.control_scroll.setWidget(self.control_panel)
        bottom_layout.addWidget(self.control_scroll)
        bottom_layout.setStretch(2, 1)

        self.read_current_pose()

    def _build_status_group(self):
        box = QGroupBox("Nova 5 状态")
        layout = QFormLayout(box)

        self.ip_value_label = QLabel(self.robot_ip)
        self.mode_value_label = QLabel("-")
        self.speed_value_label = QLabel("-")
        self.di_value_label = QLabel("-")
        self.do_value_label = QLabel("-")
        self.coord_value_label = QLabel(self.coord_type)

        layout.addRow("机械臂 IP", self.ip_value_label)
        layout.addRow("RobotMode", self.mode_value_label)
        layout.addRow("速度比例", self.speed_value_label)
        layout.addRow("点动坐标系", self.coord_value_label)
        layout.addRow("数字输入", self.di_value_label)
        layout.addRow("数字输出", self.do_value_label)
        self.control_layout.addWidget(box)

    def _build_command_group(self):
        box = QGroupBox("基础控制")
        layout = QGridLayout(box)

        self.speed_factor_spin = QSpinBox()
        self.speed_factor_spin.setRange(1, 100)
        self.speed_factor_spin.setValue(50)
        self.user_index_spin = QSpinBox()
        self.user_index_spin.setRange(0, 9)
        self.tool_index_spin = QSpinBox()
        self.tool_index_spin.setRange(0, 9)

        self.power_button = QPushButton("上电")
        self.enable_button = QPushButton("使能")
        self.clear_error_button = QPushButton("清错")
        self.reset_button = QPushButton("复位")
        self.stop_button = QPushButton("停止")
        self.drag_button = QPushButton("进入拖拽")
        self.read_pose_button = QPushButton("读取姿态")
        self.sync_target_button = QPushButton("当前值写入目标")
        self.apply_speed_button = QPushButton("下发速度")
        self.user_coord_button = QPushButton("点动坐标: User")
        self.tool_coord_button = QPushButton("点动坐标: Tool")

        layout.addWidget(self.power_button, 0, 0)
        layout.addWidget(self.enable_button, 0, 1)
        layout.addWidget(self.clear_error_button, 0, 2)
        layout.addWidget(self.reset_button, 1, 0)
        layout.addWidget(self.stop_button, 1, 1)
        layout.addWidget(self.drag_button, 1, 2)

        layout.addWidget(QLabel("速度 %"), 2, 0)
        layout.addWidget(self.speed_factor_spin, 2, 1)
        layout.addWidget(self.apply_speed_button, 2, 2)
        layout.addWidget(QLabel("User"), 3, 0)
        layout.addWidget(self.user_index_spin, 3, 1)
        layout.addWidget(QLabel("Tool"), 4, 0)
        layout.addWidget(self.tool_index_spin, 4, 1)
        layout.addWidget(self.user_coord_button, 3, 2)
        layout.addWidget(self.tool_coord_button, 4, 2)
        layout.addWidget(self.read_pose_button, 5, 0)
        layout.addWidget(self.sync_target_button, 5, 1, 1, 2)

        self.power_button.clicked.connect(self.power_on)
        self.enable_button.clicked.connect(self.toggle_enable)
        self.clear_error_button.clicked.connect(self.clear_error)
        self.reset_button.clicked.connect(self.reset_robot)
        self.stop_button.clicked.connect(self.stop_motion)
        self.drag_button.clicked.connect(self.toggle_drag)
        self.read_pose_button.clicked.connect(self.read_current_pose)
        self.sync_target_button.clicked.connect(self.sync_current_to_target)
        self.apply_speed_button.clicked.connect(self.apply_speed_factor)
        self.user_coord_button.clicked.connect(lambda: self.set_coord_type("user"))
        self.tool_coord_button.clicked.connect(lambda: self.set_coord_type("tool"))

        self.control_layout.addWidget(box)

    def _build_feedback_group(self):
        box = QGroupBox("当前位姿")
        layout = QHBoxLayout(box)

        tcp_box = QGroupBox("TCP")
        tcp_layout = QFormLayout(tcp_box)
        for axis in POSE_AXES:
            edit = QLineEdit("0.000")
            edit.setReadOnly(True)
            self.pose_display_edits[axis] = edit
            tcp_layout.addRow(axis, edit)

        joint_box = QGroupBox("关节")
        joint_layout = QFormLayout(joint_box)
        for axis in JOINT_AXES:
            edit = QLineEdit("0.000")
            edit.setReadOnly(True)
            self.joint_display_edits[axis] = edit
            joint_layout.addRow(axis, edit)

        layout.addWidget(tcp_box)
        layout.addWidget(joint_box)
        self.control_layout.addWidget(box)

    def _build_jog_group(self):
        box = QGroupBox("XYZRxRyRz 点动")
        layout = QGridLayout(box)

        note = QLabel("按下开始点动，松开停止。")
        layout.addWidget(note, 0, 0, 1, 3)

        for row, axis in enumerate(POSE_AXES, start=1):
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

        self.control_layout.addWidget(box)

    def _build_target_group(self):
        box = QGroupBox("目标位姿")
        layout = QGridLayout(box)

        for row, axis in enumerate(POSE_AXES):
            spin = QDoubleSpinBox()
            spin.setDecimals(3)
            spin.setRange(-9999.0, 9999.0)
            spin.setSingleStep(1.0 if row < 3 else 0.5)
            self.target_spinboxes[axis] = spin
            layout.addWidget(QLabel(axis), row, 0)
            layout.addWidget(spin, row, 1)

        self.movj_button = QPushButton("MovJ")
        self.movl_button = QPushButton("MovL")
        self.movj_button.clicked.connect(self.move_to_target_j)
        self.movl_button.clicked.connect(self.move_to_target_l)
        layout.addWidget(self.movj_button, 6, 0)
        layout.addWidget(self.movl_button, 6, 1)

        self.control_layout.addWidget(box)

    def robot_init(self):
        self.dashboard = DobotApiDashboard(self.robot_ip, self.dashboard_port)
        validate_socket(self.dashboard, self.dashboard_port)

        response = self.dashboard.RobotMode()
        if not isinstance(response, str) or not response.strip():
            raise ConnectionError(
                f"Nova 5 Dashboard 无响应: {self.robot_ip}:{self.dashboard_port}。"
                "请确认 IP 正确，且 29999 端口可达。"
            )

        ensure_tcp_mode(response)
        self.current_robot_mode = parse_robot_mode(response)
        print(
            f"已连接 Nova 5 Dashboard: {self.robot_ip}:{self.dashboard_port}，"
            f"RobotMode={response.strip()}"
        )

    def start_feedback(self):
        self.feedback_thread = FeedbackThread(self.robot_ip, self.feedback_port)
        self.feedback_thread.feedback_updated.connect(self.handle_feedback)
        self.feedback_thread.message.connect(lambda text: print(text))
        self.feedback_thread.start()

    def button_multi(self, msg):
        if msg == "open_cam":
            self.start_cam = not self.start_cam
            if self.start_cam:
                self.ui.pushButton.setText("关闭相机")
                self.camera_timer.start()
            else:
                self.camera_timer.stop()
                self.ui.pushButton.setText("开启相机")
                self.ui.label.clear()
        elif self.saving.acquire(blocking=False):
            try:
                frame = self.camera.read()
                th.Thread(target=self.save_frame, args=(frame,), daemon=True).start()
            except Exception as exc:
                self.saving.release()
                print(f"采集失败 {exc}")

    def save_frame(self, frame):
        try:
            path = self.session.save(frame, parse_pose(self.dashboard.GetPose()))
            print(f"已保存 {path}")
        except Exception as exc:
            print(f"保存失败 {exc}")
        finally:
            self.saving.release()

    def update_camera_frame(self):
        if not self.start_cam:
            return
        try:
            img = self.camera.read(wait=False)
            if img is None:
                return
            h, w, ch = img.shape
            self.ui.label.setPixmap(
                QtGui.QPixmap.fromImage(QImage(img, w, h, ch * w, QImage.Format_BGR888))
            )
        except Exception as exc:
            print(f"相机刷新失败: {exc}")
            self.start_cam = False
            self.camera_timer.stop()
            self.ui.pushButton.setText("开启相机")

    def handle_feedback(self, data: dict):
        self.current_robot_mode = data["robot_mode"]
        self.current_tcp_pose = data["tcp_pose"]
        self.current_joint_pose = data["joint_pose"]
        self.mode_value_label.setText(
            f"{self.current_robot_mode} / {ROBOT_MODE_TEXT.get(self.current_robot_mode, 'UNKNOWN')}"
        )
        self.speed_value_label.setText(f"{data['speed_scaling']:.1f}%")
        self.di_value_label.setText(bin(data["digital_inputs"])[2:].rjust(64, "0"))
        self.do_value_label.setText(bin(data["digital_outputs"])[2:].rjust(64, "0"))
        self.enable_button.setText(
            "下使能" if self.current_robot_mode in {5, 6, 7, 8, 10, 11} else "使能"
        )
        self.drag_button.setText(
            "退出拖拽" if self.current_robot_mode == 6 else "进入拖拽"
        )
        self.refresh_feedback_display()

    def refresh_feedback_display(self):
        for axis, value in zip(POSE_AXES, self.current_tcp_pose):
            self.pose_display_edits[axis].setText(f"{value:.3f}")
        for axis, value in zip(JOINT_AXES, self.current_joint_pose):
            self.joint_display_edits[axis].setText(f"{value:.3f}")

    def call_dashboard(self, command_name: str, func):
        try:
            response = func()
            print(f"{command_name}: {response.strip()}")
            return response
        except Exception as exc:
            print(f"{command_name} 失败: {exc}")
            return None

    def set_coord_type(self, coord: str):
        self.coord_type = coord
        self.coord_value_label.setText(coord)
        print(f"点动坐标系切换为 {coord}")

    def current_coord_type_value(self) -> int:
        return 2 if self.coord_type == "tool" else 1

    def power_on(self):
        self.call_dashboard("PowerOn", lambda: self.dashboard.PowerOn())

    def toggle_enable(self):
        if self.current_robot_mode in {5, 6, 7, 8, 10, 11}:
            response = self.call_dashboard(
                "DisableRobot", lambda: self.dashboard.DisableRobot()
            )
        else:
            response = self.call_dashboard(
                "EnableRobot", lambda: self.dashboard.EnableRobot()
            )
        if response is not None:
            self.read_robot_mode()

    def clear_error(self):
        response = self.call_dashboard(
            "ClearError", lambda: self.dashboard.ClearError()
        )
        if response is not None:
            self.read_robot_mode()

    def reset_robot(self):
        response = self.call_dashboard(
            "ResetRobot", lambda: self.dashboard.ResetRobot()
        )
        if response is not None:
            self.read_robot_mode()

    def stop_motion(self):
        self.stop_jog()
        self.call_dashboard("Stop", lambda: self.dashboard.Stop())

    def toggle_drag(self):
        if self.current_robot_mode == 6:
            response = self.call_dashboard(
                "StopDrag", lambda: self.dashboard.StopDrag()
            )
        else:
            response = self.call_dashboard(
                "StartDrag", lambda: self.dashboard.StartDrag()
            )
        if response is not None:
            self.read_robot_mode()

    def apply_speed_factor(self):
        speed = self.speed_factor_spin.value()
        self.call_dashboard("SpeedFactor", lambda: self.dashboard.SpeedFactor(speed))

    def start_jog(self, axis: str):
        coord_type = self.current_coord_type_value()
        user_index = self.user_index_spin.value()
        tool_index = self.tool_index_spin.value()
        response = self.call_dashboard(
            f"MoveJog({axis})",
            lambda: self.dashboard.MoveJog(
                axis, coordtype=coord_type, user=user_index, tool=tool_index
            ),
        )
        if response is not None:
            error_id = parse_error_id(response)
            if error_id != 0:
                print(f"点动失败: {response.strip()}")

    def stop_jog(self):
        try:
            response = self.dashboard.MoveJog("")
            print(f"MoveJog(stop): {response.strip()}")
        except Exception as exc:
            print(f"MoveJog(stop) 失败: {exc}")

    def read_robot_mode(self):
        response = self.call_dashboard("RobotMode", lambda: self.dashboard.RobotMode())
        if response is None:
            return
        self.current_robot_mode = parse_robot_mode(response)
        self.mode_value_label.setText(
            f"{self.current_robot_mode} / {ROBOT_MODE_TEXT.get(self.current_robot_mode, 'UNKNOWN')}"
        )
        self.enable_button.setText(
            "下使能" if self.current_robot_mode in {5, 6, 7, 8, 10, 11} else "使能"
        )
        self.drag_button.setText(
            "退出拖拽" if self.current_robot_mode == 6 else "进入拖拽"
        )

    def read_current_pose(self):
        pose_resp = self.call_dashboard("GetPose", lambda: self.dashboard.GetPose())
        joint_resp = self.call_dashboard("GetAngle", lambda: self.dashboard.GetAngle())
        if pose_resp is None or joint_resp is None:
            return
        self.current_tcp_pose = parse_braced_floats(pose_resp)
        self.current_joint_pose = parse_braced_floats(joint_resp)
        self.refresh_feedback_display()
        self.sync_current_to_target()
        self.read_robot_mode()

    def sync_current_to_target(self):
        for axis, value in zip(POSE_AXES, self.current_tcp_pose):
            self.target_spinboxes[axis].setValue(value)
        print("已将当前 TCP 位姿写入目标值")

    def move_to_target_j(self):
        target = [self.target_spinboxes[axis].value() for axis in POSE_AXES]
        user_index = self.user_index_spin.value()
        tool_index = self.tool_index_spin.value()
        response = self.call_dashboard(
            "MovJ",
            lambda: self.dashboard.MovJ(*target, 0, user=user_index, tool=tool_index),
        )
        if response is not None and parse_error_id(response) != 0:
            print(f"MovJ 下发失败: {response.strip()}")

    def move_to_target_l(self):
        target = [self.target_spinboxes[axis].value() for axis in POSE_AXES]
        user_index = self.user_index_spin.value()
        tool_index = self.tool_index_spin.value()
        response = self.call_dashboard(
            "MovL",
            lambda: self.dashboard.MovL(*target, 0, user=user_index, tool=tool_index),
        )
        if response is not None and parse_error_id(response) != 0:
            print(f"MovL 下发失败: {response.strip()}")

    def outputWritten(self, text):
        cursor = self.ui.textEdit.textCursor()
        cursor.movePosition(QtGui.QTextCursor.End)
        cursor.insertText(text)
        self.ui.textEdit.setTextCursor(cursor)
        self.ui.textEdit.ensureCursorVisible()

    def flush(self):
        pass

    def write(self, text):
        self.textWritten.emit(str(text))

    def cleanup(self):
        self.start_cam = False
        if self.camera_timer is not None:
            self.camera_timer.stop()
        try:
            self.stop_jog()
        except Exception:
            pass
        if self.feedback_thread is not None:
            self.feedback_thread.stop()
            self.feedback_thread = None
        try:
            self.camera.close()
        except Exception:
            pass
        try:
            self.dashboard.close()
        except Exception:
            pass

    def closeEvent(self, event):
        self.cleanup()
        super().closeEvent(event)

    def run(self):
        pass


if __name__ == "__main__":
    robot_ip = sys.argv[1] if len(sys.argv) > 1 else "192.168.5.102"
    app = QApplication(sys.argv)
    try:
        q = QtCY(robot_ip=robot_ip)
    except Exception as exc:
        print(f"初始化失败: {exc}")
        sys.exit(1)
    app.aboutToQuit.connect(q.cleanup)
    q.run()
    q.ui.show()
    sys.exit(app.exec())
