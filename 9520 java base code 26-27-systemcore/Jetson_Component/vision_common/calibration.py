"""Chessboard camera calibration, driven from the web UI.

Print a chessboard, tape it flat, then from the UI: Start -> take 15-30
snapshots from many angles and distances (fill the corners of the image too)
-> Compute -> Save. Results are stored per camera at the current resolution.
"""

from __future__ import annotations

import threading

import cv2
import numpy as np


class Calibrator:
    def __init__(self, cols: int, rows: int, square: float):
        if cols < 3 or rows < 3 or square <= 0:
            raise ValueError("board needs at least 3x3 inner corners and a positive square size")
        self.cols, self.rows, self.square = int(cols), int(rows), float(square)
        grid = np.zeros((self.rows * self.cols, 3), np.float32)
        grid[:, :2] = np.mgrid[0:self.cols, 0:self.rows].T.reshape(-1, 2) * self.square
        self._grid = grid
        self._img_points: list[np.ndarray] = []
        self._size: tuple[int, int] | None = None
        self._lock = threading.Lock()
        self.last_corners: np.ndarray | None = None
        self.result: dict | None = None

    @property
    def count(self) -> int:
        return len(self._img_points)

    def find(self, gray: np.ndarray, accurate: bool = True) -> np.ndarray | None:
        flags = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY if accurate else 0
        ok, corners = cv2.findChessboardCornersSB(gray, (self.cols, self.rows), flags=flags)
        return corners if ok else None

    def snapshot(self, gray: np.ndarray) -> bool:
        corners = self.find(gray)
        with self._lock:
            self.last_corners = corners
            if corners is None:
                return False
            size = (gray.shape[1], gray.shape[0])
            if self._size and self._size != size:
                raise ValueError("resolution changed during calibration; start again")
            self._size = size
            self._img_points.append(corners)
            return True

    def compute(self) -> dict:
        with self._lock:
            if len(self._img_points) < 8:
                raise ValueError(f"need at least 8 good snapshots, have {len(self._img_points)}")
            obj = [self._grid] * len(self._img_points)
            rms, k, dist, _, _ = cv2.calibrateCamera(obj, self._img_points, self._size, None, None)
            w, h = self._size
            self.result = {
                "fx": float(k[0, 0]), "fy": float(k[1, 1]), "cx": float(k[0, 2]), "cy": float(k[1, 2]),
                "dist": [float(x) for x in dist.reshape(-1)], "width": w, "height": h, "rms": float(rms),
                "snapshots": len(self._img_points),
            }
            return self.result

    def draw(self, frame: np.ndarray, gray: np.ndarray) -> None:
        """Preview overlay: a quick (less accurate) search on the live frame."""
        corners = self.find(gray, accurate=False)
        if corners is not None:
            cv2.drawChessboardCorners(frame, (self.cols, self.rows), corners, True)
