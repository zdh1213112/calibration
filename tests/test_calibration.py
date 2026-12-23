import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from handeye.calibration import CalibrationCY, solve_handeye
from handeye.cli import main
from handeye.records import write_capture
from handeye.robots.dobot import parse_pose
from handeye.session import Session


def transform(angles, xyz):
    mat = np.eye(4)
    mat[:3, :3] = Rotation.from_rotvec(angles).as_matrix()
    mat[:3, 3] = xyz
    return mat


class CalibrationTests(unittest.TestCase):
    def test_both_directions(self):
        rng = np.random.default_rng(42)
        robot = [
            transform(rng.uniform(-0.6, 0.6, 3), rng.uniform(-200, 200, 3))
            for _ in range(15)
        ]
        expected = transform([0.2, -0.3, 0.5], [23, 45, 67])
        fixed = transform([0.3, 0.4, 0.1], [10, 30, 800])
        for mode in ("eye_in_hand", "eye_to_hand"):
            with self.subTest(mode=mode):
                board = []
                for pose in robot:
                    motion = np.linalg.inv(pose) if mode == "eye_in_hand" else pose
                    board.append(np.linalg.inv(expected) @ motion @ fixed)
                np.testing.assert_allclose(
                    solve_handeye(robot, board, mode), expected, atol=1e-7
                )

    def test_bad_poses(self):
        for count in [2, 5]:
            with self.assertRaises(ValueError):
                solve_handeye([np.eye(4)] * count, [np.eye(4)] * count, "eye_to_hand")

    def test_sample(self):
        folder = Path(__file__).resolve().parents[1] / "data/calib_20260430"
        with tempfile.TemporaryDirectory() as tmp:
            main(
                [
                    "solve",
                    "--folder",
                    str(folder),
                    "--type",
                    "eye_in_hand",
                    "--output",
                    tmp,
                ]
            )
            report = json.loads((Path(tmp) / "calib_result.json").read_text())
            self.assertEqual(report["indices"], list(range(10)))
            self.assertEqual(report["transform"], "rgb_to_tcp")
            self.assertLess(report["reprojection_rms_px"], 1)
            for name in ("rotation_rms_deg", "translation_rms_mm"):
                self.assertTrue(np.isfinite(report[name]))
            reference = np.loadtxt(folder / "calib_result.txt", delimiter=",")
            result = np.loadtxt(Path(tmp) / "calib_result.txt", delimiter=",")
            np.testing.assert_allclose(result[:3, 3], reference[:3, 3], atol=0.1)
            np.testing.assert_allclose(result[:3, :3], reference[:3, :3], atol=0.001)

    def test_saved_board_and_exclusions(self):
        folder = Path(__file__).resolve().parents[1] / "data/calib_20260430"
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for path in folder.iterdir():
                if path.suffix == ".png" or path.name in (
                    "xarm_data.txt",
                    "calib_para.txt",
                ):
                    (root / path.name).symlink_to(path)
            write_capture(
                root, dict(board=[11, 8, 22.5], excluded=[1, 3], tool_note="Tool 0")
            )
            options = [
                "solve",
                "--folder",
                tmp,
                "--type",
                "eye_in_hand",
                "--output",
                tmp,
            ]
            main(options)
            report = json.loads((root / "calib_result.json").read_text())
            self.assertEqual(report["indices"], [0, 2, 4, 5, 6, 7, 8, 9])
            self.assertEqual(report["board"], [11, 8, 22.5])
            self.assertEqual(report["capture"]["tool_note"], "Tool 0")
            main([*options, "--chess-len", "25"])
            self.assertEqual(
                json.loads((root / "calib_result.json").read_text())["board"],
                [11, 8, 25],
            )

    def test_dobot(self):
        pose = parse_pose("0,{10,20,30,1,0,90},GetPose();")
        np.testing.assert_allclose(pose, [10, 20, 30, np.pi / 180, 0, np.pi / 2])
        for value in ["-1,{},GetPose();", "Not Tcp", "0,{1,2}"]:
            with self.assertRaises((ValueError, RuntimeError)):
                parse_pose(value)

    def test_session(self):
        intr = SimpleNamespace(
            fx=120.0, fy=120.0, ppx=40.0, ppy=30.0, width=80, height=60, coeffs=[0] * 5
        )
        with tempfile.TemporaryDirectory() as tmp:
            session = Session(intr, tmp)
            frame = np.zeros((60, 80, 3), dtype=np.uint8)
            with self.assertRaises(ValueError):
                session.save(frame, [np.nan] * 6)
            with self.assertRaises(ValueError):
                session.save(frame[:40], [0] * 6)
            with patch("handeye.session.cv2.imencode", return_value=(False, None)):
                with self.assertRaises(OSError):
                    session.save(frame, [0] * 6)
            self.assertFalse((session.path / "xarm_data.txt").exists())
            self.assertEqual(session.save(frame, [0] * 6).name, "0.png")
            self.assertNotEqual(session.path, Session(intr, tmp).path)
            calibration = CalibrationCY(session.path, "eye_in_hand")
            np.testing.assert_equal(calibration.load_camera_intrinsics()[0][0, 0], 120)
            self.assertEqual(
                list(calibration.get_file_data(session.path / "xarm_data.txt")), ["0"]
            )
