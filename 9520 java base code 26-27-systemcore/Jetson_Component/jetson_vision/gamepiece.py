"""YOLO game-piece detection + 3D position from the depth image.

Uses Ultralytics YOLO. For the Jetson Orin Nano, export your trained model to a
TensorRT FP16 engine ON the Jetson (engines are tied to the GPU + TensorRT version):

    yolo export model=best.pt format=engine half=True imgsz=640

A nano model (yolo11n / yolov8n) as an FP16 engine needs roughly 100-300 MB of
GPU memory, leaving room for ZED depth. Use a smaller imgsz (e.g. 416) or
everyNFrames > 1 if the GPU is busy.
"""

from __future__ import annotations

import logging
import math
import os
from dataclasses import dataclass

import cv2
import numpy as np

from .geometry3d import mount_transform, pixel_to_camera

log = logging.getLogger(__name__)


@dataclass
class Detection:
    cls: int
    conf: float
    box: tuple[int, int, int, int]  # x1, y1, x2, y2 pixels


@dataclass
class GamePiece:
    cls: int
    name: str
    conf: float
    x: float  # robot frame (m), +X forward
    y: float  # +Y left
    z: float
    distance: float  # horizontal distance from robot center
    angle: float  # degrees, + = left of robot forward
    box: tuple[int, int, int, int]


class YoloDetector:
    def __init__(self, gp_cfg: dict, base_dir: str):
        self.cfg = gp_cfg
        path = gp_cfg["model"]
        if not os.path.isabs(path):
            path = os.path.join(base_dir, path)
        self.path = path
        self.names: list[str] = []
        if gp_cfg["model"] == "mock":  # test mode: orange blobs, no GPU or model needed
            self.model = None
            self.names = ["game_piece"]
            return
        if not os.path.exists(path):
            raise FileNotFoundError(f"model not found: {path}")
        try:
            from ultralytics import YOLO
        except ImportError as e:
            raise RuntimeError("ultralytics not installed (pip install ultralytics)") from e
        self.model = YOLO(path, task="detect")
        names = getattr(self.model, "names", None) or {}
        self.names = [names[i] for i in sorted(names)] if isinstance(names, dict) else list(names)
        log.info("YOLO model %s loaded, classes %s", path, self.names)

    def detect(self, bgr: np.ndarray) -> list[Detection]:
        c = self.cfg
        if self.model is None:
            return _mock_detect(bgr)
        res = self.model.predict(bgr, imgsz=int(c["imgsz"]), conf=float(c["confidence"]), iou=float(c["iou"]),
                                 half=bool(c["half"]), max_det=int(c["maxDetections"]), verbose=False)
        out = []
        if not res:
            return out
        boxes = res[0].boxes
        xyxy = boxes.xyxy.cpu().numpy().astype(int)
        cls = boxes.cls.cpu().numpy().astype(int)
        conf = boxes.conf.cpu().numpy()
        targets = set(c["targetClasses"])
        for b, k, p in zip(xyxy, cls, conf):
            if targets and int(k) not in targets:
                continue
            out.append(Detection(int(k), float(p), tuple(int(v) for v in b)))
        return out


def _mock_detect(bgr: np.ndarray) -> list[Detection]:
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (5, 150, 150), (25, 255, 255))
    out = []
    for cnt in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        x, y, w, h = cv2.boundingRect(cnt)
        if w * h > 30:
            out.append(Detection(0, 0.99, (x, y, x + w, y + h)))
    return out


def locate(dets: list[Detection], depth: np.ndarray, K: np.ndarray, mount: dict, gp_cfg: dict,
           names: list[str]) -> list[GamePiece]:
    """3D position of each detection: median depth of the box center region."""
    R, t = mount_transform(mount)
    frac = min(1.0, max(0.05, float(gp_cfg["depthSampleFraction"])))
    out = []
    h, w = depth.shape[:2]
    for d in dets:
        x1, y1, x2, y2 = d.box
        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
        hw, hh = (x2 - x1) * frac / 2, (y2 - y1) * frac / 2
        r0, r1 = int(max(0, cy - hh)), int(min(h, cy + hh + 1))
        c0, c1 = int(max(0, cx - hw)), int(min(w, cx + hw + 1))
        patch = depth[r0:r1, c0:c1]
        vals = patch[np.isfinite(patch) & (patch > 0)]
        if vals.size < 3:
            continue
        z = float(np.median(vals))
        p = R @ pixel_to_camera(cx, cy, z, K) + t
        off = float(gp_cfg.get("centerOffset", 0.0))
        if off:  # depth sees the front surface; push back toward the piece's center
            dxy = p[:2] - t[:2]
            n = math.hypot(*dxy)
            if n > 1e-6:
                p[:2] += dxy / n * off
        dist = math.hypot(p[0], p[1])
        if dist > float(gp_cfg["maxDistance"]):
            continue
        name = names[d.cls] if 0 <= d.cls < len(names) else str(d.cls)
        out.append(GamePiece(d.cls, name, d.conf, float(p[0]), float(p[1]), float(p[2]), dist,
                             math.degrees(math.atan2(p[1], p[0])), d.box))
    out.sort(key=lambda g: g.distance)
    return out
