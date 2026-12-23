"""Shared RealSense controls for the read-only and Nova 5 capture windows."""

from concurrent.futures import ThreadPoolExecutor
from time import monotonic

from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (
    QApplication,
    QComboBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from .camera import DEFAULT_MODE, RealSense, list_devices, mode_text
from .robots import ROBOTS
from .session import Session
from .workspace import CaptureWorkspace


def open_camera(serial, mode, root):
    camera = RealSense(*mode, serial=serial)
    try:
        return camera, Session(camera.intrinsics, root, camera=camera)
    except Exception:
        camera.close()
        raise


class CameraPanel(QWidget):
    """Serialize SDK operations without blocking Qt during discovery or startup."""

    opened = Signal(object)
    disconnected = Signal()
    recorded = Signal(object)
    stopping = Signal()
    frame_ready = Signal(object)

    def __init__(
        self,
        preview,
        save_button,
        read_pose,
        *,
        custom_preview=False,
        root="data",
        serial=None,
        mode=DEFAULT_MODE,
    ):
        super().__init__()
        self.custom_preview = custom_preview
        self.preview = preview
        self.save_button = save_button
        self.read_pose = read_pose
        self.root = root
        self.serial = serial
        self.mode = mode
        self.camera = self.session = None
        self.executor = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        self.devices = QComboBox()
        self.devices.setMinimumWidth(330)
        self.modes = QComboBox()
        self.modes.setMinimumWidth(205)
        self.refresh_button = QPushButton("刷新设备")
        self.toggle = QPushButton("开启相机")
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.status.setTextFormat(Qt.PlainText)
        self.status.setTextInteractionFlags(Qt.TextSelectableByMouse)
        row = QHBoxLayout()
        for widget in (self.devices, self.modes, self.refresh_button, self.toggle):
            row.addWidget(widget)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addLayout(row)
        layout.addWidget(self.status)
        self.refresh_button.clicked.connect(self.scan)
        self.devices.currentIndexChanged.connect(self.select_device)
        self.modes.currentIndexChanged.connect(self.update_controls)
        self.toggle.clicked.connect(self.toggle_camera)
        self.save_button.clicked.connect(self.save)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(25)
        self.scan()

    def update_controls(self):
        idle = self.pending is None
        active = self.camera is not None
        self.devices.setEnabled(idle and not active and self.devices.count() > 1)
        self.modes.setEnabled(idle and not active and self.modes.count() > 0)
        self.refresh_button.setEnabled(idle and not active)
        self.toggle.setEnabled(
            idle and (active or self.modes.currentData() is not None)
        )
        self.toggle.setText("关闭相机" if active else "开启相机")
        self.save_button.setEnabled(idle and active)

    def submit(self, operation, callback, *args):
        self.pending = self.executor.submit(operation, *args), callback
        self.update_controls()

    def scan(self):
        self.devices.clear()
        self.modes.clear()
        self.status.setText("正在查找 RealSense…")
        self.submit(list_devices, self.show_devices)

    def show_devices(self, devices):
        self.devices.addItem("请选择相机" if devices else "未检测到相机")
        for device in devices:
            self.devices.addItem(f"{device.name} · SN {device.serial}", device)
        if not devices:
            self.status.setText("未检测到 RealSense，请检查 USB 连接后刷新设备。")
            return
        if self.serial:
            index = next(
                (i for i, d in enumerate(devices, 1) if d.serial == self.serial), None
            )
            if index is None:
                self.status.setText(
                    f"未找到 SN {self.serial}，请重新连接后刷新，或手动选择其他设备。"
                )
                return
        elif len(devices) == 1:
            index = 1
        else:
            self.status.setText(
                "检测到多台相机，请按序列号选择设备和模式，再点击开启相机。"
            )
            return
        self.devices.setCurrentIndex(index)
        if self.modes.currentData() == self.mode:
            self.toggle_camera()

    def select_device(self):
        self.modes.clear()
        device = self.devices.currentData()
        if device is None:
            self.status.setText("请选择相机。")
            self.update_controls()
            return
        for mode in device.modes:
            self.modes.addItem(mode_text(mode), mode)
        if not device.modes:
            self.status.setText("此设备没有可用的 BGR8 彩色模式。")
        elif self.mode in device.modes:
            self.modes.setCurrentIndex(device.modes.index(self.mode))
            self.status.setText("请确认彩色模式后开启相机。")
        else:
            self.modes.setPlaceholderText("请选择彩色模式")
            self.modes.setCurrentIndex(-1)
            self.status.setText(f"设备不支持 {mode_text(self.mode)}，请选择其他模式。")
        self.update_controls()

    def toggle_camera(self):
        if self.camera is not None:
            self.disconnect_camera("相机已关闭。再次开启将新建采集目录。")
            return
        self.serial = self.devices.currentData().serial
        self.mode = self.modes.currentData()
        self.status.setText(f"正在开启 SN {self.serial}…")
        self.submit(open_camera, self.connected, self.serial, self.mode, self.root)

    def connected(self, result):
        self.camera, self.session = result
        self.last_frame = monotonic()
        self.opened.emit(self.session)
        self.status.setText(f"采集目录 {self.session.path} · 请在机械臂静止后保存")
        print(
            f"{self.camera.name} SN {self.serial} · {mode_text(self.mode)} · {self.session.path}"
        )

    def disconnect_camera(self, message):
        camera = self.camera
        self.camera = self.session = None
        self.preview.clear()
        self.disconnected.emit()
        self.status.setText(message)
        self.submit(camera.close, lambda _: None)

    def save(self):
        self.status.setText("正在获取新画面和位姿…")
        self.submit(self.snapshot, self.saved, self.camera, self.session)

    def snapshot(self, camera, session):
        frame = camera.read()
        start = monotonic()
        pose = self.read_pose()
        elapsed = (monotonic() - start) * 1000
        path = session.save(frame, pose)
        return path, frame, pose, elapsed

    def saved(self, result):
        path = result[0]
        self.last_frame = monotonic()
        self.status.setText(f"已保存 {path}")
        self.recorded.emit(result)

    def tick(self):
        if self.pending:
            future, callback = self.pending
            if not future.done():
                return
            self.pending = None
            try:
                callback(future.result())
            except Exception as exc:
                self.status.setText(f"操作失败：{exc}")
            self.update_controls()
            return
        if self.camera is None:
            return
        try:
            frame = self.camera.read(wait=False)
            if frame is None:
                if monotonic() - self.last_frame > 3:
                    raise RuntimeError("连续 3 秒未收到画面")
                return
            self.last_frame = monotonic()
            if self.custom_preview:
                self.frame_ready.emit(frame)
                return
            h, w, _ = frame.shape
            image = QImage(frame.data, w, h, frame.strides[0], QImage.Format_BGR888)
            self.preview.setPixmap(
                QPixmap.fromImage(image).scaled(self.preview.size(), Qt.KeepAspectRatio)
            )
        except Exception as exc:
            self.disconnect_camera(f"相机断开：{exc}。重新连接后请刷新设备。")

    def shutdown(self):
        self.timer.stop()
        self.executor.shutdown(wait=True)
        if self.pending:
            future, callback = self.pending
            self.pending = None
            if callback == self.connected and future.exception() is None:
                self.camera, _ = future.result()
            elif callback == self.saved and future.exception() is None:
                self.saved(future.result())
        self.stopping.emit()
        if self.camera is not None:
            try:
                self.camera.close()
            except RuntimeError:
                pass
            self.camera = None


class CaptureWindow(CaptureWorkspace):
    def __init__(self, read_pose, *, robot="", address="", **options):
        super().__init__(robot, address)
        panel = CameraPanel(
            self.preview, self.save, read_pose, custom_preview=True, **options
        )
        self.attach(panel)


def run(args):
    app = QApplication([])
    with ROBOTS[args.robot](args.address) as read_pose:
        window = CaptureWindow(
            read_pose,
            robot=args.robot,
            address=args.address,
            root=args.root,
            serial=args.serial,
            mode=(args.width, args.height, args.fps),
        )
        try:
            window.show()
            app.exec()
        finally:
            window.panel.shutdown()
