import argparse
import ast
import glob
import os

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

np.set_printoptions(suppress=True)


class CalibrationCY:
    def __init__(self, folder_address=None, calib_type="eye_on_hand", chess_x=8, chess_y=11, chess_len=10.0): #内角点x数量，y数量，单个格子边长（单位：mm）
        self.folder_address = folder_address or self.get_latest_calib_folder()
        self.calib_type = self.normalize_calib_type(calib_type)
        self.chess_x = chess_x
        self.chess_y = chess_y
        self.chess_len = chess_len

    def normalize_calib_type(self, calib_type):
        value = str(calib_type).strip().lower()
        if value == "eye_in_hand":
            return "eye_in_hand"
        if value in {"eye_to_hand", "eye_on_hand"}:
            return "eye_to_hand"
        raise ValueError(
            "不支持的标定模式。请使用 eye_in_hand 或 eye_to_hand。"
            "为了兼容旧命令，eye_on_hand 会被视为 eye_to_hand。"
        )

    def get_latest_calib_folder(self):
        candidates = sorted(glob.glob(os.path.join("data", "calib_*")))
        if not candidates:
            raise FileNotFoundError("未找到 data/calib_* 标定数据目录")
        return candidates[-1]

    def get_sorted_png_files(self):
        png_files = glob.glob(os.path.join(self.folder_address, "*.png"))
        return sorted(
            png_files,
            key=lambda path: int(os.path.splitext(os.path.basename(path))[0]),
        )

    def get_file_data(self, file_path):
        data = {}
        with open(file_path, "r", encoding="utf-8") as file:
            for line in file:
                line = line.strip()
                if not line or ":" not in line:
                    continue
                key, value = line.split(":", 1)
                data[key] = value.strip()
        return data

    def build_end_to_base_matrix(self, pose):
        pose = list(map(float, pose))
        pos_t = pose[:3]
        pos_r = np.asarray(pose[3:], dtype=np.float64)

        # 历史数据使用弧度；部分机械臂 SDK 直接返回角度，这里做兼容。
        if np.max(np.abs(pos_r)) > 2 * np.pi + 1e-6:
            pos_r = np.deg2rad(pos_r)

        rt_e_to_b = np.eye(4, dtype=np.float64)
        rt_e_to_b[:3, :3] = Rotation.from_euler("xyz", pos_r).as_matrix()
        rt_e_to_b[:3, 3] = pos_t
        return rt_e_to_b

    def load_camera_intrinsics(self):
        calib_para = self.get_file_data(os.path.join(self.folder_address, "calib_para.txt"))
        fx = float(calib_para["fx"])
        fy = float(calib_para["fy"])
        ppx = float(calib_para["ppx"])
        ppy = float(calib_para["ppy"])
        mtx = np.array([[fx, 0, ppx], [0, fy, ppy], [0, 0, 1]], dtype=np.float64)

        if "dist_coeffs" not in calib_para:
            print("警告: calib_para.txt 中没有 dist_coeffs，回退为零畸变模型。旧数据精度可能受影响。")
            dist_coeffs = np.zeros((5, 1), dtype=np.float64)
        else:
            coeffs = [float(item.strip()) for item in calib_para["dist_coeffs"].split(",") if item.strip()]
            dist_coeffs = np.asarray(coeffs, dtype=np.float64).reshape(-1, 1)
        return mtx, dist_coeffs

    def rt_board_to_cam(self):
        r_board_to_cam, t_board_to_cam, right_index = [], [], []
        mtx, dist_coeffs = self.load_camera_intrinsics()
        png_files = self.get_sorted_png_files()
        points_obj = np.zeros((self.chess_x * self.chess_y, 3), np.float32)
        points_obj[:, :2] = (np.mgrid[0:self.chess_x, 0:self.chess_y] * self.chess_len).T.reshape(-1, 2)

        for png_file in png_files:
            image_index = int(os.path.splitext(os.path.basename(png_file))[0])
            img = cv2.imread(png_file)
            if img is None:
                print(f"跳过损坏图片: {png_file}")
                continue

            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            ret, corners = cv2.findChessboardCorners(gray, (self.chess_x, self.chess_y), None)
            if not ret:
                print(f"棋盘角点检测失败: {png_file}")
                continue

            right_index.append(image_index)
            corners_det = corners.reshape(-1, 2)
            point_1, point_2 = corners_det[self.chess_x - 1], corners_det[self.chess_x * 2 - 2]
            point_3, point_4 = corners_det[self.chess_x - 2], corners_det[self.chess_x * 2 - 3]
            (cx1, cy1), (cx2, cy2) = (point_1 + point_2) / 2, (point_3 + point_4) / 2
            diff = abs(int(gray[int(cy1), int(cx1)]) - int(gray[int(cy2), int(cx2)]))
            print(f"{png_file} diff={diff}")
            if diff > 60:
                corners = corners[::-1].astype(np.float32)

            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 0.001)
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            ret, r_vec, t_vec = cv2.solvePnP(points_obj, corners[:, 0, :], mtx, distCoeffs=dist_coeffs)
            if not ret:
                print(f"PnP 求解失败: {png_file}")
                right_index.pop()
                continue

            r_board_to_cam.append(cv2.Rodrigues(r_vec)[0])
            t_board_to_cam.append(t_vec)

        if not right_index:
            raise RuntimeError("没有可用的棋盘角点图像，无法标定")

        return r_board_to_cam, t_board_to_cam, right_index

    def rt_end_to_base(self, right_index):
        robot_data = self.get_file_data(os.path.join(self.folder_address, "xarm_data.txt"))
        r_end_to_base, t_end_to_base = [], []
        pose_indices = {int(key) for key in robot_data.keys()}
        common_indices = [idx for idx in right_index if idx in pose_indices]
        missing_pose_indices = [idx for idx in right_index if idx not in pose_indices]

        if missing_pose_indices:
            print(f"警告: 以下图片缺少机械臂位姿，已跳过: {missing_pose_indices}")
        if not common_indices:
            raise RuntimeError("没有任何图像与机械臂位姿成功配对，无法继续标定")

        for image_index in common_indices:
            key = str(image_index)
            pose = ast.literal_eval(robot_data[key])
            rt_e_to_b = self.build_end_to_base_matrix(pose)
            if self.calib_type == "eye_to_hand":
                rt_e_to_b = np.linalg.inv(rt_e_to_b)

            r_end_to_base.append(rt_e_to_b[:3, :3])
            t_end_to_base.append(rt_e_to_b[:3, 3].reshape((3, 1)))

        return r_end_to_base, t_end_to_base, common_indices

    def calib_calculation(self):
        r_board_to_cam, t_board_to_cam, right_index = self.rt_board_to_cam()
        r_end_to_base, t_end_to_base, valid_indices = self.rt_end_to_base(right_index)
        paired_board_rot = [r for r, idx in zip(r_board_to_cam, right_index) if idx in valid_indices]
        paired_board_trans = [t for t, idx in zip(t_board_to_cam, right_index) if idx in valid_indices]
        r_hand_eye, t_hand_eye = cv2.calibrateHandEye(
            r_end_to_base,
            t_end_to_base,
            paired_board_rot,
            paired_board_trans,
            cv2.CALIB_HAND_EYE_TSAI,
        )
        rt = np.vstack([np.hstack([r_hand_eye, t_hand_eye.reshape(-1, 1)]), np.array([0, 0, 0, 1])])
        print(f"{self.calib_type}:\nRT=\n{rt}")
        np.savetxt(os.path.join(self.folder_address, "calib_result.txt"), rt, delimiter=",", fmt="%.6f")
        return rt

    def run(self):
        print(f"使用数据目录: {self.folder_address}")
        self.calib_calculation()


def parse_args():
    parser = argparse.ArgumentParser(description="手眼标定计算")
    parser.add_argument("--folder", dest="folder_address", default=None, help="标定数据目录，默认自动选最新的 data/calib_*")
    parser.add_argument(
        "--type",
        dest="calib_type",
        default="eye_to_hand",
        help="eye_in_hand: 相机在手上; eye_to_hand: 相机固定在外部。兼容旧值 eye_on_hand -> eye_to_hand",
    )
    parser.add_argument("--chess-x", type=int, default=8, help="棋盘格横向角点数")
    parser.add_argument("--chess-y", type=int, default=11, help="棋盘格纵向角点数")
    parser.add_argument("--chess-len", type=float, default=10.0, help="棋盘格单元边长，单位 mm")
    return parser.parse_args()


if __name__ == "__main__":
    args = parse_args()
    calibration = CalibrationCY(
        folder_address=args.folder_address,
        calib_type=args.calib_type,
        chess_x=args.chess_x,
        chess_y=args.chess_y,
        chess_len=args.chess_len,
    )
    calibration.run()
