"""Jetson settings = the Mini PC settings (AprilTag USB cameras, detector, field,
NT) plus a "depth" section for the depth camera, game pieces and obstacles."""

from __future__ import annotations

import copy
import re
from typing import Any

from minipc_vision import config as base

DEPTH_DEFAULTS: dict[str, Any] = {
    "enabled": True,
    "name": "depth",  # NT sub-table: /JetsonVision/depth/...
    # "zed" (ZED X Mini / any ZED, needs the ZED SDK), "orbbec" (Orbbec SDK, pyorbbecsdk),
    # "realsense" (librealsense, pyrealsense2) or "mock" (simulated scene for testing).
    "backend": "zed",
    "serial": "",  # pick one camera when several are plugged in; empty = first found
    # ZED only
    "zedResolution": "SVGA",  # ZED X Mini: SVGA (960x600), HD1080, HD1200
    "zedDepthMode": "NEURAL_LIGHT",  # NEURAL_LIGHT, NEURAL, PERFORMANCE (least GPU)
    # Orbbec / RealSense / mock
    "width": 640,
    "height": 480,
    "fps": 30,
    "minDepth": 0.3,
    "maxDepth": 6.0,
    # Depth camera mounting, same convention as the AprilTag cameras.
    "robotToCamera": {"x": 0.25, "y": 0.0, "z": 0.4, "roll": 0.0, "pitch": 15.0, "yaw": 0.0},
    # Factory intrinsics are read from the camera. Override only if the SDK can't supply them.
    "overrideIntrinsics": False,
    "intrinsics": {"fx": 0.0, "fy": 0.0, "cx": 0.0, "cy": 0.0, "dist": [0, 0, 0, 0, 0],
                   "width": 0, "height": 0, "rms": 0.0},
    "apriltags": True,  # also run AprilTags on the depth camera's color image
    "gamePieces": {
        "enabled": True,
        # Ultralytics YOLO model. A TensorRT .engine (FP16) uses the least VRAM and is fastest;
        # .onnx and .pt also work. Relative paths are inside Jetson_Component/.
        "model": "models/gamepiece.engine",
        "imgsz": 640,
        "half": True,
        "confidence": 0.5,
        "iou": 0.45,
        "maxDetections": 50,  # 2026 has hundreds of FUEL on the floor
        "everyNFrames": 1,  # run YOLO on every Nth frame to save GPU
        "classNames": [],  # filled from the model when it loads; editable labels
        "targetClasses": [],  # class ids to report; empty = all
        "depthSampleFraction": 0.4,  # center part of the box used for the depth median
        "centerOffset": 0.0,  # add this along the view direction: half the piece size = its center
        "maxDistance": 5.0,
        "captureDir": "dataset/images",  # where "Capture training image" saves frames
    },
    "obstacles": {
        "enabled": True,
        "pixelStride": 4,  # use every Nth depth pixel (speed)
        "minHeight": 0.08,  # ignore floor noise and carpet bumps below this (m)
        "maxHeight": 1.5,  # ignore things above the robot (m)
        "maxRange": 4.0,  # ignore points farther than this from the robot (m)
        "cellSize": 0.1,  # occupancy grid cell (m)
        "minPointsPerCell": 6,
        "minBoxCells": 2,  # smallest blob reported as an obstacle
        "robotLength": 0.9,  # robot footprint (with bumpers) is never an obstacle
        "robotWidth": 0.9,
        "ignoreGamePieces": True,  # don't call detected game pieces obstacles
        "sectors": 15,  # nearest-obstacle distance in this many slices of the camera's view
    },
    "streamScale": 0.5,
    "streamQuality": 60,
    "streamMaxFps": 15,
}

DEFAULTS = copy.deepcopy(base.DEFAULTS)
DEFAULTS["networktables"]["rootTable"] = "JetsonVision"
DEFAULTS["networktables"]["clientName"] = "jetson-vision"
DEFAULTS["cameras"] = []  # extra AprilTag USB cameras are optional on the Jetson
DEFAULTS["depth"] = DEPTH_DEFAULTS

BACKENDS = ("zed", "orbbec", "realsense", "mock")
_NAME_RE = re.compile(r"^[A-Za-z0-9_-]{1,32}$")


def normalize(cfg: dict[str, Any]) -> dict[str, Any]:
    cfg = dict(cfg)
    had_cameras = "cameras" in cfg
    depth = base._merge(DEPTH_DEFAULTS, cfg.pop("depth", {}) or {})
    # base.normalize would add a default USB camera; the Jetson starts with none.
    if not had_cameras:
        cfg["cameras"] = []
    nt = cfg.setdefault("networktables", {})
    nt.setdefault("rootTable", "JetsonVision")
    nt.setdefault("clientName", "jetson-vision")
    cfg = base.normalize(cfg)
    if depth["backend"] not in BACKENDS:
        raise ValueError(f"depth.backend must be one of {', '.join(BACKENDS)}")
    if not _NAME_RE.match(str(depth["name"])):
        raise ValueError("depth.name must be 1-32 letters, digits, - or _")
    if depth["name"] in [c["name"] for c in cfg["cameras"]]:
        raise ValueError(f"depth.name '{depth['name']}' is also used by a USB camera")
    gp, ob = depth["gamePieces"], depth["obstacles"]
    gp["targetClasses"] = [int(x) for x in gp["targetClasses"]]
    gp["classNames"] = [str(x) for x in gp["classNames"]]
    gp["everyNFrames"] = max(1, int(gp["everyNFrames"]))
    ob["pixelStride"] = max(1, int(ob["pixelStride"]))
    ob["sectors"] = max(1, int(ob["sectors"]))
    if float(ob["cellSize"]) <= 0:
        raise ValueError("obstacles.cellSize must be positive")
    if float(ob["minHeight"]) >= float(ob["maxHeight"]):
        raise ValueError("obstacles.minHeight must be below maxHeight")
    depth["intrinsics"]["dist"] = [float(x) for x in depth["intrinsics"].get("dist") or []]
    cfg["depth"] = depth
    return cfg


def store(path: str) -> base.ConfigStore:
    return base.ConfigStore(path, normalize_fn=normalize, defaults=DEFAULTS)
