"""Operator view for read-only capture. Camera and robot I/O live in CameraPanel."""

import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from time import monotonic

import cv2
import numpy as np
from PySide6.QtCore import QSize, Qt, QTimer
from PySide6.QtGui import QIcon, QImage, QKeySequence, QPixmap, QShortcut, QTransform
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDialog,
    QDoubleSpinBox,
    QFormLayout,
    QHBoxLayout,
    QLabel,
    QListWidget,
    QListWidgetItem,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QSizePolicy,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)
from scipy.spatial.transform import Rotation

from .board import analyze_file, detect, view_path
from .calibration import CalibrationCY
from .records import write_capture

STYLE = """
QWidget#window {background:#f2f5f8}
QWidget {color:#21364c; font-size:14px}
QWidget#card, QListWidget {background:white;border:1px solid #d8e1e9;border-radius:8px}
QLabel#heading {color:#125c68;font-weight:bold;font-size:15px}
QLabel#preview {background:#152332;color:#c7d7e4;border-radius:7px}
QPushButton,QComboBox,QSpinBox,QDoubleSpinBox {
  border:1px solid #c9d5df;background:white;border-radius:5px;padding:5px 8px}
QPushButton:hover {background:#e3f4f3;border-color:#138779}
QPushButton#save {background:#00776b;color:white;border:none;font-weight:bold}
QPushButton#save:hover {background:#006257}
QPushButton:disabled,QPushButton#save:disabled {background:#dee6ec;color:#718497}
QComboBox:disabled,QSpinBox:disabled,QDoubleSpinBox:disabled {background:#f3f6f8;color:#40556b}
QProgressBar {background:#dbe7ed;border:none;border-radius:4px}
QProgressBar::chunk {background:#008577;border-radius:4px}
QListWidget::item {padding:5px;border-radius:4px}
QListWidget::item:selected {background:#d5eeec;color:#0d504d}
"""


def row(*widgets):
    layout = QHBoxLayout()
    for widget in widgets:
        if widget is None:
            layout.addStretch()
        else:
            layout.addWidget(widget)
    return layout


def heading(text):
    label = QLabel(text)
    label.setObjectName("heading")
    return label


def pixmap(frame):
    h, w = frame.shape[:2]
    return QPixmap.fromImage(
        QImage(frame.data, w, h, frame.strides[0], QImage.Format_BGR888)
    )


def spin(value, maximum=100):
    box = QSpinBox()
    box.setRange(3, maximum)
    box.setValue(value)
    return box


def pose_text(pose):
    x, y, z = pose[:3]
    r, p, w = np.degrees(pose[3:])
    return f"X {x:.1f}    Y {y:.1f}    Z {z:.1f}  mm\nR {r:.2f}°    P {p:.2f}°    Y {w:.2f}°"


def similar(a, b, mm, deg):
    delta = Rotation.from_euler("xyz", a[3:]).inv() * Rotation.from_euler("xyz", b[3:])
    return np.linalg.norm(a[:3] - b[:3]) < mm and np.degrees(delta.magnitude()) < deg


class CaptureWorkspace(QWidget):
    def __init__(self, robot, address):
        super().__init__()
        self.robot = robot
        self.setWindowTitle(f"手眼标定 · RealSense    {robot}    {address}")
        self.setObjectName("window")
        self.setStyleSheet(STYLE)
        self.resize(1180, 760)
        self.work = ThreadPoolExecutor(max_workers=1)
        self.analysis = {}
        self.samples = []
        self.excluded = set()
        self.solving = self.live = self.reading = self.found = None
        self.session = None
        self.preview = QLabel("等待相机画面")
        self.preview.setObjectName("preview")
        self.preview.setAlignment(Qt.AlignCenter)
        self.preview.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.preview.setMinimumSize(430, 240)
        self.rotation = QComboBox()
        self.rotation.addItems(["旋转 0°", "顺时针 90°", "旋转 180°", "逆时针 90°"])
        self.overlay = QCheckBox("角点与坐标轴")
        self.overlay.setChecked(True)
        self.center = QCheckBox("十字线")
        self.fps = QLabel("— fps")

        self.save = QPushButton("保存数据   Space")
        self.save.setObjectName("save")
        self.save.setMinimumSize(190, 42)
        self.solve = QPushButton("开始标定")
        self.solve.setMinimumSize(118, 42)
        self.solve.clicked.connect(self.start_solve)
        self.omit = QPushButton("排除所选")
        self.omit.clicked.connect(self.toggle_sample)
        self.history = QListWidget()
        self.history.setFlow(QListWidget.LeftToRight)
        self.history.setIconSize(QSize(76, 48))
        self.history.setHorizontalScrollMode(QListWidget.ScrollPerPixel)
        self.history.setFixedHeight(80)
        self.history.currentRowChanged.connect(self.update_selection)
        self.history.itemDoubleClicked.connect(self.inspect)
        self.summary = QLabel()
        self.progress = QProgressBar()
        self.progress.setTextVisible(False)
        self.progress.setFixedHeight(8)
        self.progress.setMaximumWidth(138)
        self.layout_main = QVBoxLayout(self)
        self.layout_main.setSpacing(6)

        video = QVBoxLayout()
        video.addWidget(self.preview, 1)
        video.addLayout(row(self.rotation, self.overlay, self.center, None, self.fps))
        body = QHBoxLayout()
        body.addLayout(video, 1)
        body.addWidget(self.sidebar())
        self.layout_main.addLayout(body, 1)
        self.layout_main.addLayout(
            row(
                heading("样本"),
                self.summary,
                self.progress,
                QLabel("参考目标"),
                self.goal,
                None,
                QLabel("双击查看原图和检测图"),
                self.omit,
            )
        )
        self.layout_main.addWidget(self.history)
        self.notice = QLabel("静止后按空格保存，Ctrl+Z 撤销最后一组。")
        self.notice.setWordWrap(True)
        self.notice.setTextFormat(Qt.PlainText)
        self.notice.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        self.layout_main.addLayout(row(self.notice, self.solve, self.save))
        for key, action in (("Space", self.save.click), ("Ctrl+Z", self.undo)):
            shortcut = QShortcut(QKeySequence(key), self)
            shortcut.setAutoRepeat(False)
            shortcut.activated.connect(action)

    def sidebar(self):
        card = QWidget()
        card.setObjectName("card")
        card.setFixedWidth(322)
        layout = QVBoxLayout(card)
        layout.setSpacing(5)
        self.settings = QWidget()
        form = QFormLayout(self.settings)
        form.setSpacing(5)
        form.setContentsMargins(0, 0, 0, 0)
        form.setFieldGrowthPolicy(QFormLayout.AllNonFixedFieldsGrow)
        self.mode = QComboBox()
        self.mode.addItem("眼在手上   RGB → TCP", "eye_in_hand")
        self.mode.addItem("眼在手外   RGB → Base", "eye_to_hand")
        self.cols, self.rows = spin(11), spin(8)
        for box in (self.cols, self.rows):
            box.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.square = QDoubleSpinBox()
        self.square.setRange(0.01, 10000)
        self.square.setValue(25)
        self.square.setSuffix(" mm")
        self.tool = QComboBox()
        self.tool.setEditable(True)
        self.tool.addItems(["未填写", "Tool 0", "Tool 1"])
        self.tool.setToolTip("仅手动备注，请在示教器上核对当前 TCP。程序不会切换工具。")
        self.goal = spin(25, 999)
        self.goal.valueChanged.connect(self.update_progress)
        form.addRow("模式", self.mode)
        form.addRow("内角点", row(self.cols, QLabel("×"), self.rows))
        form.addRow("单格边长", self.square)
        form.addRow("工具备注", self.tool)
        layout.addLayout(row(heading("本组设置"), None, QLabel("首张保存后锁定")))
        layout.addWidget(self.settings)

        layout.addStretch()
        self.pose = QLabel("等待读取位姿")
        self.pose.setMinimumHeight(42)
        self.motion = QLabel("请核对示教器上的活动工具")
        self.motion.setStyleSheet("color:#805100")
        layout.addWidget(heading("活动 TCP 相对 Base"))
        layout.addWidget(self.pose)
        layout.addWidget(self.motion)
        layout.addStretch()
        self.quality = QLabel("等待画面")
        self.quality.setMinimumHeight(42)
        self.quality.setTextFormat(Qt.PlainText)
        self.hint = QLabel("质量提示不影响保存")
        self.hint.setWordWrap(True)
        self.hint.setStyleSheet("color:#805100")
        layout.addWidget(heading("棋盘格检测"))
        layout.addWidget(self.quality)
        layout.addWidget(self.hint)
        return card

    def attach(self, panel):
        self.panel = panel
        self.update_selection()
        self.update_progress()
        self.layout_main.insertWidget(0, panel)
        panel.opened.connect(self.open_session)
        panel.disconnected.connect(self.disconnect_view)
        panel.frame_ready.connect(self.show_frame)
        panel.recorded.connect(self.add_sample)
        panel.stopping.connect(self.stop)
        panel.save_button.clicked.connect(lambda: self.settings.setEnabled(False))
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(40)

    @property
    def board(self):
        return self.cols.value(), self.rows.value(), self.square.value()

    def open_session(self, session):
        self.session = session
        self.intrinsics = CalibrationCY(
            session.path, self.mode.currentData()
        ).load_camera_intrinsics()
        self.samples.clear()
        self.excluded.clear()
        self.history.clear()
        # Queued saves still belong to the previous directory and must finish.
        self.analysis.clear()
        self.settings.setEnabled(True)
        self.next_pose = self.next_check = self.frames = 0
        self.fps_start = monotonic()
        self.previous = self.found = None
        self.update_progress()
        self.notice.setText("静止后按空格保存，Ctrl+Z 撤销最后一组。")

    def disconnect_view(self):
        self.reading = self.live = self.found = None
        self.pose.setText("暂停读取位姿")
        self.motion.setText("相机未连接")
        self.quality.setText("等待画面")
        self.fps.setText("— fps")
        self.hint.setText("质量提示不影响保存")
        self.preview.setText("等待相机画面")

    def stop(self):
        self.timer.stop()
        self.work.shutdown(wait=True)
        self.collect_samples()

    def closeEvent(self, event):
        self.panel.shutdown()
        super().closeEvent(event)

    def show_frame(self, frame):
        now = monotonic()
        self.frames += 1
        if now - self.fps_start >= 1:
            self.fps.setText(f"{self.frames / (now - self.fps_start):.0f} fps")
            self.fps_start, self.frames = now, 0
        if (
            self.live is None
            and now >= self.next_check
            and not self.solving
            and not self.analysis
        ):
            self.next_check = now + 0.2
            self.live = (
                now,
                self.board,
                frame[::8, ::8, 1].copy(),
                self.work.submit(
                    detect, frame, self.board, *self.intrinsics, quick=True
                ),
            )
        if self.found and (
            now - self.detected_at > 0.55
            or self.checked_board != self.board
            or self.board_moved(frame)
        ):
            self.found = None
            self.quality.setText("正在检测…")
            self.hint.clear()
        if self.center.isChecked() or (self.overlay.isChecked() and self.found):
            frame = frame.copy()
            if self.overlay.isChecked() and self.found:
                self.found.draw(frame, self.board, *self.intrinsics)
            if self.center.isChecked():
                h, w = frame.shape[:2]
                cv2.drawMarker(
                    frame, (w // 2, h // 2), (255, 230, 40), cv2.MARKER_CROSS, 42, 2
                )
        image = pixmap(frame)
        if self.rotation.currentIndex():
            image = image.transformed(
                QTransform().rotate(self.rotation.currentIndex() * 90)
            )
        self.preview.setPixmap(image.scaled(self.preview.size(), Qt.KeepAspectRatio))

    def board_moved(self, frame):
        # Suppress stale overlays on moving frames between asynchronous detections.
        x, y, w, h = cv2.boundingRect(self.found.corners)
        area = np.s_[y // 8 : (y + h) // 8 + 1, x // 8 : (x + w) // 8 + 1]
        change = cv2.absdiff(self.checked_image[area], frame[::8, ::8, 1][area])
        return change.mean() > 20

    def poll(self):
        if self.panel.pending is None and not self.samples:
            self.settings.setEnabled(True)
        if self.panel.camera and not self.panel.pending:
            if self.reading and self.reading.done():
                try:
                    self.show_pose(self.reading.result())
                except Exception as exc:
                    self.previous = None
                    self.pose.setText("位姿读取失败，正在重试")
                    self.motion.setText("请检查机械臂连接")
                    self.pose.setToolTip(str(exc))
                self.reading = None
            if not self.reading and monotonic() >= self.next_pose:
                self.next_pose = monotonic() + 0.25
                self.reading = self.panel.executor.submit(self.panel.read_pose)
        if self.live and self.live[-1].done():
            self.detected_at, self.checked_board, self.checked_image, task = self.live
            self.live = None
            try:
                self.found = task.result() if self.checked_board == self.board else None
                self.show_quality()
            except Exception as exc:
                self.found = None
                self.quality.setText("预览检测失败")
                self.quality.setToolTip(str(exc))
                self.hint.setText("可继续保存原图")
        self.collect_samples()
        if self.solving and self.solving.done():
            self.finish_solve()
        self.solve.setEnabled(self.can_solve())

    def collect_samples(self):
        for index, task in list(self.analysis.items()):
            if task.done():
                del self.analysis[index]
                if not task.cancelled():
                    self.finish_sample(index, task)

    def show_pose(self, raw):
        pose = np.asarray(raw, dtype=float)
        if pose.shape != (6,) or not np.isfinite(pose).all():
            raise ValueError("需要 6 个有限位姿值")
        self.pose.setToolTip(
            "位置单位 mm，姿态按 Roll、Pitch、Yaw 显示，保存时使用弧度"
        )
        self.pose.setText(pose_text(pose))
        if self.previous is not None and not similar(pose, self.previous, 1, 0.5):
            text = "位姿变化中，建议静止后保存"
        elif any(
            similar(pose, s["pose"], 10, 5)
            for i, s in enumerate(self.samples)
            if i not in self.excluded
        ):
            text = "与已有姿态接近，可换个角度"
        else:
            text = "请核对示教器上的活动工具"
        self.motion.setText(text)
        self.previous = pose.copy()

    def show_quality(self):
        self.quality.setToolTip(
            "深度为棋盘格原点在相机光轴上的 Z 值。清晰度为角点区域拉普拉斯方差。"
        )
        d = self.found
        self.hint.setStyleSheet("color:#805100")
        if d is None:
            self.quality.setText("尚未识别完整棋盘格")
            self.hint.setText("请检查内角点数和取景，仍可保存")
            return
        self.quality.setText(
            f"已识别 {len(d.corners)} 点    深度 {d.transform[2, 3]:.0f} mm\n"
            f"重投影 {d.rms:.2f} px    清晰度 {d.sharpness:.0f}"
        )
        if d.edge:
            self.hint.setText("棋盘靠近边缘，建议留些余量")
        elif d.sharpness < 40:
            self.hint.setText("可能偏模糊，请检查对焦和光照")
        elif d.rms > 1:
            self.hint.setText("重投影偏高，可检查板面和反光")
        else:
            self.hint.setStyleSheet("color:#00776b")
            self.hint.setText("棋盘完整，静止后可保存")

    def persist(self):
        try:
            write_capture(
                self.session.path,
                dict(
                    robot=self.robot,
                    mode=self.mode.currentData(),
                    board=self.board,
                    tool_note=self.tool.currentText(),
                    excluded=sorted(self.excluded),
                    samples=self.samples,
                ),
            )
            return True
        except OSError as exc:
            self.notice.setText(f"无法写入采集记录，请检查目录权限和空间。{exc}")
            return False

    def add_sample(self, result):
        path, frame, pose, elapsed = result
        index = int(path.stem)
        self.settings.setEnabled(False)
        self.samples.append(
            dict(
                index=index,
                pose=np.asarray(pose, dtype=float).tolist(),
                pose_read_ms=round(elapsed, 2),
            )
        )
        thumb = pixmap(frame).scaled(
            self.history.iconSize(), Qt.KeepAspectRatio, Qt.SmoothTransformation
        )
        self.history.addItem(QListWidgetItem(QIcon(thumb), ""))
        self.history.setCurrentRow(index)
        self.notice.setText(
            f"已保存 {path.name}   ·   位姿读取 {elapsed:.0f} ms   ·   Ctrl+Z 撤销"
        )
        self.persist()
        self.analysis[index] = self.work.submit(
            analyze_file, path, self.board, self.intrinsics
        )
        self.refresh_item(index)

    def finish_sample(self, index, task):
        sample = self.samples[index]
        if task.exception():
            sample["error"] = str(task.exception())
        else:
            d, view_error = task.result()
            sample["reprojection_rms_px"] = d.rms if d else None
            if view_error:
                sample["view_error"] = view_error
                self.notice.setText(
                    f"{index}.png 原图已保存，检测图写入失败。{view_error}"
                )
        self.refresh_item(index)
        self.persist()

    def refresh_item(self, index):
        sample = self.samples[index]
        item = self.history.item(index)
        error = sample.get("reprojection_rms_px")
        state = "未识别" if error is None else f"{error:.2f} px"
        if index in self.excluded:
            state = "已排除"
        elif index in self.analysis:
            state = "检测中"
        elif "error" in sample:
            state = "检测失败"
        elif "view_error" in sample:
            state = "检测图未保存"
        item.setText(f"#{index:02d}\n{state}")
        if self.history.currentRow() == index:
            self.history.doItemsLayout()
            self.history.scrollToItem(item)
        item.setToolTip(
            pose_text(sample["pose"])
            + f"\n位姿读取 {sample['pose_read_ms']:.1f} ms\n"
            + sample.get("error", sample.get("view_error", ""))
        )
        self.update_selection()
        self.update_progress()

    def update_progress(self):
        kept = len(self.samples) - len(self.excluded)
        found = sum(
            i not in self.excluded and s.get("reprojection_rms_px") is not None
            for i, s in enumerate(self.samples)
        )
        self.summary.setText(
            f"已保存 {len(self.samples)}    保留 {kept}    已识别 {found}"
        )
        self.progress.setMaximum(self.goal.value())
        self.progress.setValue(min(kept, self.goal.value()))
        self.solve.setEnabled(self.can_solve())

    def update_selection(self):
        index = self.history.currentRow()
        self.omit.setText("恢复所选" if index in self.excluded else "排除所选")
        self.omit.setEnabled(index >= 0 and not self.solving)

    def toggle_sample(self):
        index = self.history.currentRow()
        if index < 0 or self.solving:
            return
        self.excluded.symmetric_difference_update({index})
        if not self.persist():
            self.excluded.symmetric_difference_update({index})
            return
        self.refresh_item(index)
        action = "已排除" if index in self.excluded else "已恢复"
        self.notice.setText(f"{action} {index}.png，原图和位姿均保留。")

    def undo(self):
        for index in reversed(range(len(self.samples))):
            if index not in self.excluded:
                self.history.setCurrentRow(index)
                self.toggle_sample()
                return

    def inspect(self, item):
        index = self.history.row(item)
        file = self.session.path / f"{index}.png"
        dialog = QDialog(self)
        layout = QVBoxLayout(dialog)
        image = QLabel()
        view = view_path(file)

        def display(annotated):
            path = view if annotated else file
            dialog.setWindowTitle(str(path))
            image.setPixmap(
                QPixmap(str(path)).scaled(
                    900, 520, Qt.KeepAspectRatio, Qt.SmoothTransformation
                )
            )

        if index not in self.analysis and view.is_file():
            toggle = QCheckBox("显示棋盘格检测图")
            toggle.toggled.connect(display)
            toggle.setChecked(True)
            layout.addWidget(toggle)
        else:
            display(False)
        layout.addWidget(image)
        layout.addWidget(QLabel(item.toolTip()))
        dialog.exec()
        dialog.deleteLater()

    def can_solve(self):
        return (
            len(self.samples) > len(self.excluded)
            and self.solving is None
            and self.panel.pending is None
        )

    def start_solve(self):
        if not self.can_solve() or not self.persist():
            return
        mode = self.mode.currentData()
        self.output = Path("outputs") / self.session.path.name / mode
        calibration = CalibrationCY(
            self.session.path, mode, *self.board, output=self.output, debug=False
        )
        self.solving = self.work.submit(calibration.run)
        self.panel.setEnabled(False)
        self.save.setEnabled(False)
        self.solve.setEnabled(False)
        self.update_selection()
        self.notice.setText("正在用保留的原图计算外参…")

    def finish_solve(self):
        task, self.solving = self.solving, None
        self.panel.setEnabled(True)
        self.panel.update_controls()
        self.update_selection()
        self.update_progress()
        try:
            task.result()
            report = json.loads(
                (self.output / "calib_result.json").read_text(encoding="utf-8")
            )
        except Exception as exc:
            self.notice.setText(f"未完成标定，请检查样本。{exc}")
            return
        self.notice.setText(f"结果已保存至 {self.output}")
        dialog = QDialog(self)
        dialog.setWindowTitle("手眼标定结果")
        layout = QVBoxLayout(dialog)
        layout.addWidget(
            heading(
                f"{self.mode.currentText()}    ·    有效配对 {len(report['indices'])} 组"
            )
        )
        layout.addWidget(
            QLabel(
                f"重投影 RMS   {report['reprojection_rms_px']:.3f} px\n"
                f"组内一致性 RMS   {report['translation_rms_mm']:.2f} mm    {report['rotation_rms_deg']:.3f}°\n"
                "请用未参与标定的姿态独立验证精度。"
            )
        )
        matrix = QPlainTextEdit(
            np.array2string(
                np.array(report["matrix"]), precision=7, suppress_small=True
            )
        )
        matrix.setReadOnly(True)
        matrix.setStyleSheet("font-family:monospace")
        matrix.setMinimumSize(590, 118)
        layout.addWidget(QLabel("变换矩阵   ·   平移单位 mm"))
        layout.addWidget(matrix)
        path = QLabel(str(self.output.resolve()))
        path.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(path)
        close = QPushButton("返回采集")
        close.clicked.connect(dialog.accept)
        layout.addWidget(close)
        dialog.exec()
        dialog.deleteLater()
