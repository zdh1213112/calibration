from contextlib import contextmanager


@contextmanager
def xarm(address):
    from xarm.wrapper import XArmAPI

    arm = XArmAPI(address, is_radian=True)

    def read_pose():
        code, pose = arm.get_position(is_radian=True)
        if code:
            raise RuntimeError(f"xArm get_position 错误 {code}")
        return pose

    try:
        yield read_pose
    finally:
        arm.disconnect()
