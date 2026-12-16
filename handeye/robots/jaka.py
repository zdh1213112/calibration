import ctypes
import os
import sys
from contextlib import contextmanager
from pathlib import Path


@contextmanager
def jaka(address):
    sdk = Path(os.environ.get("JAKA_SDK_DIR", "model")).resolve()
    ctypes.CDLL(str(sdk / "libjakaAPI.so"))
    sys.path.insert(0, str(sdk))
    try:
        import jkrc
    finally:
        sys.path.pop(0)

    arm = jkrc.RC(address)
    status = arm.login()
    if status[0]:
        raise ConnectionError(f"JAKA login 错误 {status}")

    def read_pose():
        result = arm.get_tcp_position()
        if result[0]:
            raise RuntimeError(f"JAKA get_tcp_position 错误 {result[0]}")
        return result[1]

    try:
        yield read_pose
    finally:
        arm.logout()
