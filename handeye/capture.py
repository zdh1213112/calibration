"""Manual snapshots, taken after the operator has stopped the robot."""

from contextlib import closing

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import QApplication, QLabel, QPushButton, QVBoxLayout, QWidget

from .camera import RealSense
from .robots import ROBOTS
from .session import Session


class CaptureWindow(QWidget):
    def __init__(self, camera, read_pose, session):
        super().__init__()
        self.camera = camera
        self.read_pose = read_pose
        self.session = session
        self.setWindowTitle(f"手眼标定 · {session.path}")
        layout = QVBoxLayout(self)
        self.preview = QLabel()
        self.preview.setFixedSize(960, 540)
        self.preview.setAlignment(Qt.AlignCenter)
        self.status = QLabel("待机械臂完全静止后保存")
        save = QPushButton("保存数据")
        save.clicked.connect(self.save)
        for widget in (self.preview, save, self.status):
            layout.addWidget(widget)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(33)

    def refresh(self):
        try:
            frame = self.camera.read(wait=False)
            if frame is None:
                return
            h, w, _ = frame.shape
            image = QImage(frame.data, w, h, frame.strides[0], QImage.Format_BGR888)
            self.preview.setPixmap(
                QPixmap.fromImage(image).scaled(self.preview.size(), Qt.KeepAspectRatio)
            )
        except Exception as exc:
            self.preview.setText(str(exc))

    def save(self):
        try:
            frame = self.camera.read()
            path = self.session.save(frame, self.read_pose())
            self.status.setText(f"已保存 {path}")
        except Exception as exc:
            self.status.setText(f"保存失败 {exc}")


def run(args):
    app = QApplication([])
    with (
        ROBOTS[args.robot](args.address) as read_pose,
        closing(RealSense(args.width, args.height, args.fps, args.serial)) as camera,
    ):
        session = Session(camera.intrinsics, args.root)
        print(f"数据目录 {session.path}")
        window = CaptureWindow(camera, read_pose, session)
        window.show()
        app.exec()
