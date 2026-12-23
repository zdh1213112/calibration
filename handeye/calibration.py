"""Offline checkerboard calibration. All transforms use millimetres."""

import ast
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from .board import detect
from .records import read_capture


def solve_handeye(robot, board, mode):
    """Inputs are TCP → base and board → RGB homogeneous matrices."""
    if mode not in ("eye_in_hand", "eye_to_hand"):
        raise ValueError("未知手眼标定模式")
    if len(robot) != len(board) or len(robot) < 3:
        raise ValueError("至少需要 3 组配对的图像和位姿")
    poses = np.asarray(robot, dtype=float)
    if mode == "eye_to_hand":
        poses = np.linalg.inv(poses)
    rotations = poses[:, :3, :3]
    axes = Rotation.from_matrix(rotations @ rotations[0].T).as_rotvec()
    if np.linalg.matrix_rank(axes, tol=1e-5) < 2:
        raise ValueError("姿态变化不足，请绕至少两个不平行的轴旋转")
    r, t = cv2.calibrateHandEye(
        list(rotations),
        list(poses[:, :3, 3:]),
        [b[:3, :3] for b in board],
        [b[:3, 3:] for b in board],
        method=cv2.CALIB_HAND_EYE_TSAI,
    )
    result = np.eye(4)
    result[:3, :3] = r
    result[:3, 3] = t.ravel()
    if not np.isfinite(result).all():
        raise ValueError("求解失败，请检查机械臂姿态和角点")
    return result


class CalibrationCY:
    def __init__(
        self,
        folder_address=None,
        calib_type="eye_on_hand",
        chess_x=8,
        chess_y=11,
        chess_len=10.0,
        *,
        output=None,
        debug=True,
    ):
        self.folder_address = Path(folder_address or self.get_latest_calib_folder())
        if not self.folder_address.is_dir():
            raise FileNotFoundError(f"找不到采集目录 {self.folder_address}")
        self.output = Path(output or self.folder_address)
        self.debug_path = self.output / "debug_view" if debug else None
        self.calib_type = self.normalize_calib_type(calib_type)
        if min(chess_x, chess_y) < 3 or not np.isfinite(chess_len) or chess_len <= 0:
            raise ValueError("每边至少 3 个内角点，格长必须为正数")
        self.chess_x, self.chess_y, self.chess_len = chess_x, chess_y, chess_len

    @staticmethod
    def normalize_calib_type(value):
        value = value.strip().lower()
        if value == "eye_on_hand":
            print("兼容旧参数 eye_on_hand，按 eye_to_hand 处理")
            return "eye_to_hand"
        if value not in ("eye_in_hand", "eye_to_hand"):
            raise ValueError("请指定 eye_in_hand 或 eye_to_hand")
        return value

    @staticmethod
    def get_latest_calib_folder():
        folders = sorted(
            p
            for p in Path("data").glob("calib_*")
            if p.is_dir() and (p / "xarm_data.txt").is_file()
        )
        if not folders:
            raise FileNotFoundError("未找到 data/calib_* 标定数据目录")
        return folders[-1]

    @staticmethod
    def get_file_data(path):
        data = {}
        for line in Path(path).read_text(encoding="utf-8").splitlines():
            if not line.strip() or line.lstrip().startswith("#"):
                continue
            key, sep, value = line.partition(":")
            key = key.strip()
            if not sep or key in data:
                raise ValueError(f"{path} 字段重复或格式错误 {line}")
            data[key] = value.strip()
        return data

    @staticmethod
    def build_end_to_base_matrix(pose, angle_unit="auto"):
        pose = np.asarray(pose, dtype=float)
        if pose.shape != (6,) or not np.isfinite(pose).all():
            raise ValueError("无效机械臂位姿，需要六个数值")
        angles = pose[3:]
        # Legacy files sometimes contained degrees. New adapters always emit radians.
        degrees = angle_unit == "deg" or (
            angle_unit == "auto" and bool(np.max(np.abs(angles)) > 2 * np.pi + 1e-4)
        )
        rt = np.eye(4)
        rt[:3, :3] = Rotation.from_euler("xyz", angles, degrees=degrees).as_matrix()
        rt[:3, 3] = pose[:3]
        return rt

    def load_camera_intrinsics(self):
        data = self.get_file_data(self.folder_address / "calib_para.txt")
        fx, fy, cx, cy = (float(data[k]) for k in ("fx", "fy", "ppx", "ppy"))
        matrix = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])
        if "dist_coeffs" not in data:
            print("警告：旧数据缺少畸变参数，使用零畸变")
        dist = np.array(
            [float(x) for x in data.get("dist_coeffs", "0,0,0,0,0").split(",")]
        )
        if (
            fx <= 0
            or fy <= 0
            or not np.isfinite(matrix).all()
            or not np.isfinite(dist).all()
            or dist.size not in (4, 5, 8, 12, 14)
        ):
            raise ValueError("相机内参或畸变系数无效")
        self.camera_info = {
            k: data[k] for k in ("camera_model", "camera_serial") if k in data
        }
        if self.camera_info:
            self.camera_info.update(
                {k: int(data[k]) for k in ("width", "height", "fps") if k in data}
            )
        self.angle_unit = data.get("angle_unit", "auto")
        if self.angle_unit not in ("rad", "deg", "auto"):
            raise ValueError("angle_unit 应为 rad 或 deg")
        self.size = (
            (int(data["height"]), int(data["width"])) if "width" in data else None
        )
        return matrix, dist

    def observations(self):
        poses = self.get_file_data(self.folder_address / "xarm_data.txt")
        matrix, dist = self.load_camera_intrinsics()
        self.capture = read_capture(self.folder_address)
        excluded = set(self.capture.get("excluded", []))
        self.errors = []
        pattern = self.chess_x, self.chess_y, self.chess_len
        files = [p for p in self.folder_address.glob("*.png") if p.stem.isdecimal()]
        for path in sorted(files, key=lambda p: int(p.stem)):
            if int(path.stem) in excluded:
                continue
            if path.stem not in poses:
                print(f"跳过 {path.name}，缺少位姿")
                continue
            image = cv2.imread(str(path))
            if image is None:
                print(f"跳过不可读图片 {path}")
                continue
            if self.size is None:
                self.size = image.shape[:2]
            if self.size != image.shape[:2]:
                raise ValueError(f"{path} 分辨率与本组数据不一致")
            found = detect(image, pattern, matrix, dist)
            if found is None:
                print(f"跳过 {path.name}，未能求解棋盘格位姿")
                continue
            self.errors.append(found.rms)
            board = found.transform
            if self.debug_path:
                self.debug_path.mkdir(parents=True, exist_ok=True)
                found.draw(image, pattern, matrix, dist)
                if not cv2.imwrite(str(self.debug_path / f"vis_{path.name}"), image):
                    raise OSError("角点预览保存失败")
            yield (
                int(path.stem),
                self.build_end_to_base_matrix(
                    ast.literal_eval(poses[path.stem]), self.angle_unit
                ),
                board,
            )

    def run(self):
        print(f"数据目录 {self.folder_address}")
        pairs = list(self.observations())
        result = solve_handeye(
            [p[1] for p in pairs], [p[2] for p in pairs], self.calib_type
        )
        target = "tcp" if self.calib_type == "eye_in_hand" else "base"
        report = dict(
            mode=self.calib_type,
            transform=f"rgb_to_{target}",
            unit="mm",
            board=[self.chess_x, self.chess_y, self.chess_len],
            indices=[p[0] for p in pairs],
            matrix=result.tolist(),
        )
        # A stationary board should have a constant transform in base (or TCP
        # for an external camera). These are in-sample residuals, not accuracy.
        fixed = np.stack(
            [
                (arm if self.calib_type == "eye_in_hand" else np.linalg.inv(arm))
                @ result
                @ board
                for _, arm, board in pairs
            ]
        )
        offsets = fixed[:, :3, 3] - fixed[:, :3, 3].mean(axis=0)
        rotations = Rotation.from_matrix(fixed[:, :3, :3])
        angles = (rotations.mean().inv() * rotations).magnitude()
        report["reprojection_rms_px"] = float(np.sqrt(np.mean(np.square(self.errors))))
        report["translation_rms_mm"] = float(
            np.sqrt(np.mean(np.sum(offsets**2, axis=1)))
        )
        report["rotation_rms_deg"] = float(np.rad2deg(np.sqrt(np.mean(angles**2))))
        if self.capture:
            report["capture"] = {
                k: v for k, v in self.capture.items() if k != "samples"
            }
        if self.camera_info:
            report["camera"] = self.camera_info
        self.output.mkdir(parents=True, exist_ok=True)
        np.savetxt(self.output / "calib_result.txt", result, delimiter=",", fmt="%.6f")
        (self.output / "calib_result.json").write_text(
            json.dumps(report, indent=2) + "\n", encoding="utf-8"
        )
        print(
            f"有效配对 {len(pairs)} 组，RGB → {target} (mm)\n{result}\n结果目录 {self.output}"
        )
        return result
