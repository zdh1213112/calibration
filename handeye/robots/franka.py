from contextlib import contextmanager


@contextmanager
def franka(address):
    import requests

    def read_pose():
        response = requests.post(address.rstrip("/") + "/getpos_euler", timeout=3)
        response.raise_for_status()
        pose = response.json()["pose"]
        return [v * 1000 for v in pose[:3]] + pose[3:]

    yield read_pose
