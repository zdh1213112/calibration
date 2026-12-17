"""One capture session per directory. Pose units are mm and radians."""

from datetime import datetime
from pathlib import Path
from threading import Lock

import cv2
import numpy as np


class Session:
    def __init__(self, intrinsics, root="data", *, camera=None):
        self.path = Path(root) / datetime.now().strftime("calib_%Y%m%d_%H%M%S_%f")
        self.path.mkdir(parents=True, exist_ok=False)
        self.lock = Lock()
        self.count = 0
        self.size = (intrinsics.height, intrinsics.width)
        fields = {
            key: getattr(intrinsics, key)
            for key in ("fx", "fy", "ppx", "ppy", "width", "height")
        }
        if camera is not None:
            fields.update(
                camera_model=camera.name,
                camera_serial=camera.serial,
                fps=camera.mode[2],
            )
        fields["angle_unit"] = "rad"
        fields["dist_coeffs"] = ",".join(map(str, intrinsics.coeffs))
        (self.path / "calib_para.txt").write_text(
            "".join(f"{key}:{value}\n" for key, value in fields.items()),
            encoding="utf-8",
        )

    def save(self, image, pose):
        values = np.asarray(pose, dtype=float)
        if values.shape != (6,) or not np.isfinite(values).all():
            raise ValueError("需要 6 个有限位姿值 (mm, rad)")
        if image.shape[:2] != self.size:
            raise ValueError("图像尺寸与相机内参不符")
        ok, encoded = cv2.imencode(".png", image)
        if not ok:
            raise OSError("PNG 编码失败")
        with self.lock:
            path = self.path / f"{self.count}.png"
            with path.open("xb") as stream:
                stream.write(encoded.tobytes())
            try:
                with (self.path / "xarm_data.txt").open(
                    "a", encoding="utf-8"
                ) as stream:
                    stream.write(f"{self.count}:{values.tolist()}\n")
            except OSError:
                path.unlink()
                raise
            self.count += 1
            return path
