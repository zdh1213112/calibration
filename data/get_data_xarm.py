"""旧路径兼容入口。仅采集，不发送运动指令。"""
from pathlib import Path
import sys

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from handeye.cli import main
    main(["capture", "--robot", "xarm", "--address", "192.168.1.200", *sys.argv[1:]])
