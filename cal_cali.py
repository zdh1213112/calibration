"""兼容原有命令。新项目请使用 python -m handeye solve。"""

import argparse
from handeye.calibration import CalibrationCY as CalibrationCY
from handeye.cli import run_solve, solve_options


def parse_args():
    parser = argparse.ArgumentParser(description="手眼标定（旧版入口）")
    solve_options(parser, legacy=True)
    return parser.parse_args()


if __name__ == "__main__":
    run_solve(parse_args(), legacy=True)
