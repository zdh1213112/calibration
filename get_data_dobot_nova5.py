# “使用示例：python3 /home/zdh/calibration/get_data_dobot_nova5.py 192.168.5.102”
import os
import re
import sys
import threading as th
import time

import cv2
import numpy as np
import pyrealsense2 as rs
from PySide6 import QtCore, QtGui, QtUiTools
from PySide6.QtCore import QEventLoop, QTimer
from PySide6.QtGui import QImage
from PySide6.QtWidgets import QApplication, QMainWindow

from dobot_nova5.TCP_IP_Python_V4.dobot_api import DobotApiDashboard

np.set_printoptions(precision=4, suppress=True)


class QtCY(QMainWindow):
    textWritten = QtCore.Signal(str)

    def __init__(self, robot_ip="192.168.5.102"):
        super().__init__()
        self.robot_ip = robot_ip
        self.start_cam = False
        self.color_image2 = None
        self.depth_image2 = None

        self.realsense_init()
        self.robot_init()
        self.qt_init()
        self.cali_init()

    def qt_init(self):
        self.ui = QtUiTools.QUiLoader().load("model/calib_franka.ui")
        self.ui.pushButton.clicked.connect(lambda: self.button_multi(msg="open_cam"))
        self.ui.pushButton_2.clicked.connect(lambda: self.button_multi(msg="save_data"))

        sys.stdout = self
        sys.stderr = self
        self.ui.textEdit.connect(sys.stdout, QtCore.SIGNAL("textWritten(QString)"), self.outputWritten)
        print("终端信息显示中")

    def cali_init(self):
        t_time = time.strftime("%Y%m%d", time.localtime())
        self.folder_address = f"data/calib_{t_time}"
        if os.path.exists(self.folder_address):
            print(f"文件夹已存在: {self.folder_address}")
        else:
            os.makedirs(self.folder_address)
            print(f"创建成功: {self.folder_address}")

        fx, fy, ppx, ppy = self.intr2.fx, self.intr2.fy, self.intr2.ppx, self.intr2.ppy
        dist_coeffs = ",".join(f"{float(v):.12g}" for v in self.intr2.coeffs)
        self.calib_intr = {"fx": fx, "fy": fy, "ppx": ppx, "ppy": ppy, "dist_coeffs": dist_coeffs}
        with open(f"{self.folder_address}/calib_para.txt", "w", encoding="utf-8") as file:
            for key, value in self.calib_intr.items():
                file.write(f"{key}:{value}\n")
        print(self.calib_intr)

        existing = sorted(
            [
                int(os.path.splitext(file_name)[0])
                for file_name in os.listdir(self.folder_address)
                if file_name.endswith(".png") and os.path.splitext(file_name)[0].isdigit()
            ]
        )
        self.img_num = existing[-1] + 1 if existing else 0
        print(f"当前采集起始编号: {self.img_num}")

    def robot_init(self):
        self.dashboard = DobotApiDashboard(self.robot_ip, 29999)
        sock = getattr(self.dashboard, "socket_dobot", 0)
        if sock == 0:
            raise ConnectionError(
                f"无法连接 Nova 5 Dashboard: {self.robot_ip}:29999。"
                "请确认机械臂 IP、电脑网段，以及控制器已切换到 TCP/IP 模式。"
            )

        try:
            sock.getpeername()
        except OSError as exc:
            raise ConnectionError(
                f"无法连接 Nova 5 Dashboard: {self.robot_ip}:29999。"
                "当前传入的 IP 很可能不是机械臂控制器 IP，或者 29999 端口未打开。"
            ) from exc

        response = self.dashboard.RobotMode()
        if not isinstance(response, str) or not response.strip():
            raise ConnectionError(
                f"Nova 5 Dashboard 无响应: {self.robot_ip}:29999。"
                "请确认 IP 正确，且 29999 端口可达。"
            )

        if "Not Tcp" in response:
            raise ConnectionError(
                f"已连到 {self.robot_ip}:29999，但机械臂当前不是 TCP/IP 控制模式。"
            )

        print(f"已连接 Nova 5 Dashboard: {self.robot_ip}:29999，RobotMode={response.strip()}")

    def realsense_init(self):
        self.pipeline2 = rs.pipeline()
        rs_config2 = rs.config()
        rs_config2.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
        rs_config2.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 30)
        self.align2 = rs.align(rs.stream.color)
        cfg2 = self.pipeline2.start(rs_config2)
        self.intr2 = cfg2.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.depth_scale2 = cfg2.get_device().first_depth_sensor().get_depth_scale()
        print(f"depth_scale={self.depth_scale2}")
        self.mtx2 = np.array(
            [[self.intr2.fx, 0, self.intr2.ppx], [0, self.intr2.fy, self.intr2.ppy], [0, 0, 1]],
            dtype=np.float64,
        )

    def get_image2(self):
        frames = self.pipeline2.wait_for_frames()
        aligned_frames = self.align2.process(frames)
        color_frame = aligned_frames.get_color_frame()
        depth_frame = aligned_frames.get_depth_frame()
        if not color_frame or not depth_frame:
            raise RuntimeError("未获取到 RealSense 图像帧")
        self.color_image2 = np.asanyarray(color_frame.get_data())
        self.depth_image2 = np.asanyarray(depth_frame.get_data())

    def button_multi(self, msg):
        th.Thread(target=self.multi_th, args=(msg,), daemon=True).start()

    def multi_th(self, msg):
        try:
            if msg == "open_cam":
                current_text = self.ui.pushButton.text()
                print(current_text)
                if current_text == "开启相机":
                    self.start_cam = True
                    self.ui.pushButton.setText("关闭相机")
                elif current_text == "关闭相机":
                    self.start_cam = False
                    self.ui.pushButton.setText("开启相机")

                while self.start_cam:
                    self.get_image2()
                    img = self.color_image2
                    h, w, ch = img.shape
                    self.ui.label.setPixmap(
                        QtGui.QPixmap.fromImage(QImage(img, w, h, ch * w, QImage.Format_BGR888))
                    )
                else:
                    self.ui.label.clear()

            elif msg == "save_data":
                if self.color_image2 is None:
                    self.get_image2()

                pos = self.get_pos()
                ret = cv2.imwrite(f"{self.folder_address}/{self.img_num}.png", self.color_image2)
                print(f"图片{self.img_num}保存: {ret}")
                print(f"保存位姿: {pos}")
                with open(f"{self.folder_address}/xarm_data.txt", "a", encoding="utf-8") as file:
                    file.write(f"{self.img_num}:{pos}\n")
                self.img_num += 1
        except Exception as exc:
            print(f"执行失败: {exc}")

    def parse_pose_response(self, response):
        if "Not Tcp" in response:
            raise RuntimeError("机械臂当前不在 TCP/IP 控制模式")

        match = re.match(r"\s*(-?\d+)\s*,\s*\{([^}]*)\}", response)
        if match is None:
            raise RuntimeError(f"无法解析机械臂返回值: {response!r}")

        error_id = int(match.group(1))
        if error_id != 0:
            raise RuntimeError(f"GetPose 返回错误: {response.strip()}")

        values = [float(value.strip()) for value in match.group(2).split(",") if value.strip()]
        if len(values) < 6:
            raise RuntimeError(f"GetPose 返回位姿字段不足: {response.strip()}")
        return values[:6]

    def get_pos(self):
        pose_mm_deg = self.parse_pose_response(self.dashboard.GetPose())
        pose_mm_rad = pose_mm_deg[:3] + list(np.deg2rad(pose_mm_deg[3:]))
        return [float(value) for value in pose_mm_rad]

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
        loop = QEventLoop()
        QTimer.singleShot(10, loop.quit)
        loop.exec()

    def closeEvent(self, event):
        self.start_cam = False
        try:
            self.pipeline2.stop()
        except Exception:
            pass
        try:
            self.dashboard.close()
        except Exception:
            pass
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
    q.run()
    q.ui.show()
    sys.exit(app.exec())
