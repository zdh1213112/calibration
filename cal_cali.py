# 使用示例：“python cal_cali.py --folder data/calib_20260430 --type eye_in_hand --chess-x 11 --chess-y 8 --chess-len 25”
import argparse
import ast
import glob
import os
import cv2
import numpy as np
from scipy.spatial.transform import Rotation

np.set_printoptions(suppress=True)

class CalibrationCY:
    def __init__(self, folder_address=None, calib_type="eye_on_hand", chess_x=8, chess_y=11, chess_len=10.0):
        self.folder_address = folder_address or self.get_latest_calib_folder()
        self.calib_type = self.normalize_calib_type(calib_type)
        self.chess_x = chess_x
        self.chess_y = chess_y
        self.chess_len = chess_len
        # 创建可视化结果保存路径
        self.debug_path = os.path.join(self.folder_address, "debug_view")
        if not os.path.exists(self.debug_path):
            os.makedirs(self.debug_path)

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
        if not os.path.exists(file_path):
            print(f"警告: 文件不存在 {file_path}")
            return data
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

        # 增加对角度/弧度的自动检测
        if np.max(np.abs(pos_r)) > 2 * np.pi + 1e-4:
            pos_r = np.deg2rad(pos_r)

        rt_e_to_b = np.eye(4, dtype=np.float64)
        rt_e_to_b[:3, :3] = Rotation.from_euler("xyz", pos_r).as_matrix()
        rt_e_to_b[:3, 3] = pos_t
        return rt_e_to_b

    def load_camera_intrinsics(self):
        calib_para = self.get_file_data(os.path.join(self.folder_address, "calib_para.txt"))
        fx, fy = float(calib_para["fx"]), float(calib_para["fy"])
        ppx, ppy = float(calib_para["ppx"]), float(calib_para["ppy"])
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

        # 准备棋盘格 3D 坐标
        points_obj = np.zeros((self.chess_x * self.chess_y, 3), np.float32)
        points_obj[:, :2] = (np.mgrid[0:self.chess_x, 0:self.chess_y] * self.chess_len).T.reshape(-1, 2)

        png_files = self.get_sorted_png_files()
        print(f"开始提取角点，共 {len(png_files)} 张图片...")

        for png_file in png_files:
            img = cv2.imread(png_file)
            if img is None: continue
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            
            # 1. 查找角点
            ret, corners = cv2.findChessboardCorners(gray, (self.chess_x, self.chess_y), None)
            if not ret:
                print(f"  [失败] 无法识别角点: {os.path.basename(png_file)}")
                continue

            # 2. 亚像素精化
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 0.001)
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)

            # 3. 排序纠正 (基于像素亮度对比)
            corners_det = corners.reshape(-1, 2)
            p1, p2 = corners_det[self.chess_x - 1], corners_det[self.chess_x * 2 - 2]
            p3, p4 = corners_det[self.chess_x - 2], corners_det[self.chess_x * 2 - 3]
            (cx1, cy1), (cx2, cy2) = (p1 + p2) / 2, (p3 + p4) / 2
            diff = abs(int(gray[int(cy1), int(cx1)]) - int(gray[int(cy2), int(cx2)]))
            
            if diff > 60:
                corners = corners[::-1].astype(np.float32)

            # 4. 可视化并保存
            vis_img = img.copy()
            cv2.drawChessboardCorners(vis_img, (self.chess_x, self.chess_y), corners, ret)
            # 在图片上标注文件名和 diff 值
            cv2.putText(vis_img, f"File: {os.path.basename(png_file)} Diff: {diff}", (20, 40), 
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
            save_name = os.path.join(self.debug_path, f"vis_{os.path.basename(png_file)}")
            cv2.imwrite(save_name, vis_img)

            # 5. PnP 求解
            ret, r_vec, t_vec = cv2.solvePnP(points_obj, corners, mtx, distCoeffs=dist_coeffs)
            if ret:
                r_board_to_cam.append(cv2.Rodrigues(r_vec)[0])
                t_board_to_cam.append(t_vec)
                image_index = int(os.path.splitext(os.path.basename(png_file))[0])
                right_index.append(image_index)
                print(f"  [成功] {os.path.basename(png_file)} diff={diff}")

        return r_board_to_cam, t_board_to_cam, right_index

    def rt_end_to_base(self, right_index):
        robot_data = self.get_file_data(os.path.join(self.folder_address, "xarm_data.txt"))
        r_e_to_b, t_e_to_b = [], []
        pose_indices = {int(key) for key in robot_data.keys()}
        common_indices = [idx for idx in right_index if idx in pose_indices]
        missing_pose_indices = [idx for idx in right_index if idx not in pose_indices]

        if missing_pose_indices:
            print(f"警告: 以下图片缺少机械臂位姿，已跳过: {missing_pose_indices}")
        if not common_indices:
            raise RuntimeError("没有任何图像与机械臂位姿成功配对，无法继续标定")

        for idx in common_indices:
            key = str(idx)
            pose = ast.literal_eval(robot_data[key])
            rt = self.build_end_to_base_matrix(pose)
            if self.calib_type == "eye_to_hand":
                rt = np.linalg.inv(rt)

            r_e_to_b.append(rt[:3, :3])
            t_e_to_b.append(rt[:3, 3].reshape((3, 1)))

        return r_e_to_b, t_e_to_b, common_indices

    def run(self):
        print(f"数据目录: {self.folder_address}")
        r_b2c, t_b2c, r_idx = self.rt_board_to_cam()
        r_e2b, t_e2b, valid_indices = self.rt_end_to_base(r_idx)
        paired_board_rot = [r for r, idx in zip(r_b2c, r_idx) if idx in valid_indices]
        paired_board_trans = [t for t, idx in zip(t_b2c, r_idx) if idx in valid_indices]

        # 手眼标定计算
        r_he, t_he = cv2.calibrateHandEye(
            r_e2b,
            t_e2b,
            paired_board_rot,
            paired_board_trans,
            cv2.CALIB_HAND_EYE_TSAI,
        )
        
        rt = np.vstack([np.hstack([r_he, t_he]), [0, 0, 0, 1]])
        
        print("\n" + "="*30)
        print(f"标定结果 ({self.calib_type}):")
        print(f"RT 矩阵:\n{rt}")
        # 增加物理单位提示
        print(f"平移 (mm): X={rt[0,3]:.2f}, Y={rt[1,3]:.2f}, Z={rt[2,3]:.2f}")
        print(f"平移 (m) : X={rt[0,3]/1000:.4f}, Y={rt[1,3]/1000:.4f}, Z={rt[2,3]/1000:.4f}")
        print("="*30)
        
        # 自动生成的图片在: debug_view/
        print(f"可视化图片已生成至: {self.debug_path}")
        
        np.savetxt(os.path.join(self.folder_address, "calib_result.txt"), rt, delimiter=",", fmt="%.6f")

def parse_args():
    parser = argparse.ArgumentParser(description="手眼标定计算 - 增加可视化功能")
    # 统一参数名称，去掉 dest 避免歧义
    parser.add_argument("--folder", type=str, default=None, help="标定数据目录")
    parser.add_argument(
        "--type",
        type=str,
        default="eye_to_hand",
        help="eye_in_hand: 相机在手上; eye_to_hand: 相机固定在外部。兼容旧值 eye_on_hand -> eye_to_hand",
    )
    parser.add_argument("--chess-x", type=int, default=11, help="棋盘格横向角点数")
    parser.add_argument("--chess-y", type=int, default=8, help="棋盘格纵向角点数")
    parser.add_argument("--chess-len", type=float, default=25.0, help="棋盘格单元边长 (mm)")
    return parser.parse_args()

if __name__ == "__main__":
    args = parse_args()
    # 这里直接使用 args.folder 对应上面 add_argument 中的 --folder
    calibration = CalibrationCY(
        folder_address=args.folder, 
        calib_type=args.type, 
        chess_x=args.chess_x, 
        chess_y=args.chess_y, 
        chess_len=args.chess_len
    )
    calibration.run()
