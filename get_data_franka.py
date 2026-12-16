"""兼容原有采集命令，支持可选的地址参数。"""

import sys
from handeye.cli import main

if __name__ == "__main__":
    args = sys.argv[1:]
    address = (
        args.pop(0) if args and not args[0].startswith("-") else "http://127.0.0.1:5000"
    )
    main(["capture", "--robot", "franka", "--address", address, *args])
