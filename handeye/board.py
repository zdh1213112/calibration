"""Checkerboard measurements shared by preview, saved samples and calibration."""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Detection:
    corners: np.ndarray
    transform: np.ndarray
    rms: float
    sharpness: float
    edge: bool

    def draw(self, image, board, matrix, dist):
        x, y, size = board
        cv2.drawChessboardCorners(image, (x, y), self.corners, True)
        cv2.drawFrameAxes(
            image,
            matrix,
            dist,
            cv2.Rodrigues(self.transform[:3, :3])[0],
            self.transform[:3, 3],
            2 * size,
            3,
        )


def detect(image, board, matrix, dist, *, quick=False):
    x, y, size = board
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    h, w = gray.shape
    if min(h, w) < 24:
        return None
    search = gray
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    if quick:
        flags |= cv2.CALIB_CB_FAST_CHECK
        if w > 800:
            search = cv2.resize(
                gray, (800, round(h * 800 / w)), interpolation=cv2.INTER_AREA
            )
    ok, corners = cv2.findChessboardCorners(search, (x, y), flags=flags)
    if not ok:
        return None
    if search is not gray:
        scale = np.array([w / search.shape[1], h / search.shape[0]], dtype=np.float32)
        corners[:] = (corners + 0.5) * scale - 0.5
    criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 100, 0.001)
    corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
    points = np.zeros((x * y, 3), np.float32)
    points[:, :2] = np.mgrid[0:x, 0:y].T.reshape(-1, 2) * size
    ok, r, t = cv2.solvePnP(points, corners, matrix, dist)
    if not ok or not np.isfinite([r, t]).all() or t[2, 0] <= 0:
        return None
    transform = np.eye(4)
    transform[:3, :3] = cv2.Rodrigues(r)[0]
    transform[:3, 3] = t.ravel()
    projected = cv2.projectPoints(points, r, t, matrix, dist)[0]
    # OpenCV returns either (N, 2) or (N, 1, 2) depending on the binding.
    residual = projected.reshape(-1, 2) - corners.reshape(-1, 2)
    rms = np.sqrt(np.mean(np.sum(residual ** 2, axis=1)))
    left, top, width, height = cv2.boundingRect(corners)
    edge = min(left / w, top / h, (w - left - width) / w, (h - top - height) / h) < 0.04
    roi = gray[top : top + height, left : left + width]
    sharpness = cv2.Laplacian(roi, cv2.CV_64F).var()
    return Detection(corners, transform, float(rms), float(sharpness), edge)
