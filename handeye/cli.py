"""Command-line interface, with optional capture dependencies loaded on demand."""

import argparse
from pathlib import Path

from .robots import ROBOTS


def solve_options(parser, legacy=False):
    parser.add_argument("--folder", type=Path, required=not legacy, help="采集目录")
    parser.add_argument(
        "--type",
        choices=["eye_in_hand", "eye_to_hand"] + (["eye_on_hand"] if legacy else []),
        required=not legacy,
        default="eye_to_hand",
        help="eye_in_hand 相机随末端运动，eye_to_hand 相机固定",
    )
    parser.add_argument(
        "--chess-x", type=int, default=11 if legacy else None, help="横向内角点数 (11)"
    )
    parser.add_argument(
        "--chess-y", type=int, default=8 if legacy else None, help="纵向内角点数 (8)"
    )
    parser.add_argument(
        "--chess-len",
        type=float,
        default=25 if legacy else None,
        help="单格边长 mm (25)",
    )
    parser.add_argument("--output", type=Path, help="结果目录")
    parser.add_argument(
        "--debug", action="store_true", default=legacy, help="保存角点预览图"
    )


def run_solve(args, legacy=False):
    from .calibration import CalibrationCY
    from .records import read_capture

    capture = read_capture(args.folder) if args.folder and not legacy else {}
    board = capture.get("board", [11, 8, 25])
    if (
        not isinstance(board, list)
        or len(board) != 3
        or any(type(v) is not int for v in board[:2])
        or not isinstance(board[2], (int, float))
    ):
        raise ValueError("capture.json 中棋盘格参数无效")
    output = args.output
    if not legacy and output is None:
        output = Path("outputs") / args.folder.resolve().name / args.type
    CalibrationCY(
        args.folder,
        args.type,
        args.chess_x if args.chess_x is not None else board[0],
        args.chess_y if args.chess_y is not None else board[1],
        args.chess_len if args.chess_len is not None else board[2],
        output=output,
        debug=args.debug,
    ).run()


def main(argv=None):
    parser = argparse.ArgumentParser(prog="handeye", description="棋盘格手眼标定")
    commands = parser.add_subparsers(dest="command", required=True)
    solve_options(commands.add_parser("solve", help="离线标定"))
    commands.add_parser("cameras", help="列出 RealSense 序列号及 RGB 模式，不开流")
    capture = commands.add_parser("capture", help="RealSense RGB + 机械臂位姿")
    pose = commands.add_parser("pose", help="只读取一次 TCP 位姿，不启动相机")
    for command in (capture, pose):
        command.add_argument("--robot", choices=sorted(ROBOTS), required=True)
        command.add_argument(
            "--address", required=True, help="控制器 IP 或 Franka 服务 URL"
        )
    capture.add_argument("--serial", help="RealSense 序列号")
    capture.add_argument("--width", type=int, default=1280)
    capture.add_argument("--height", type=int, default=720)
    capture.add_argument("--fps", type=int, default=30)
    capture.add_argument("--root", type=Path, default=Path("data"))
    args = parser.parse_args(argv)
    try:
        if args.command == "cameras":
            from .camera import list_devices, mode_text

            devices = list_devices()
            if not devices:
                print("未检测到 RealSense 相机")
            for device in devices:
                print(f"{device.name} · SN {device.serial}")
                print(
                    "  "
                    + (", ".join(map(mode_text, device.modes)) or "无 BGR8 彩色模式")
                )
        elif args.command == "pose":
            with ROBOTS[args.robot](args.address) as read_pose:
                print("TCP [x, y, z, roll, pitch, yaw] (mm, rad)", read_pose())
        elif args.command == "solve":
            run_solve(args)
        else:
            from .capture import run

            run(args)
    except ImportError as exc:
        parser.error(f"{exc}。请检查 pip install '.[capture]' 和对应的机械臂 SDK")
    except (ValueError, RuntimeError, OSError, KeyError, SyntaxError) as exc:
        parser.error(str(exc))
