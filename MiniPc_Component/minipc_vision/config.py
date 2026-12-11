"""Settings storage for the vision service.

All settings live in one JSON file (config/settings.json by default). The web
UI reads and writes it through the HTTP API; the service merges anything
missing with DEFAULTS so older files keep working after an update.
"""

from __future__ import annotations

import copy
import json
import os
import re
import threading
from typing import Any, Callable

DEFAULT_CAMERA: dict[str, Any] = {
    "name": "front",
    "enabled": True,
    # A /dev/video index ("0"), a device path ("/dev/video0") or, best, a stable
    # path such as "/dev/v4l/by-id/usb-Arducam_..-video-index0".
    "device": "0",
    "width": 1280,
    "height": 800,
    "fps": 60,
    "fourcc": "MJPG",
    "rotation": 0,  # 0, 90, 180, 270 (degrees clockwise), applied before detection
    "autoExposure": False,
    "exposure": 40,  # raw V4L2 value (camera specific)
    "gain": 0,
    "brightness": -1,  # -1 = leave camera default
    # Where the camera sits on the robot (WPILib axes: +X forward, +Y left, +Z up).
    # Angles in degrees. Pitch is positive when the camera points DOWN (WPILib
    # rotation about +Y), so a camera tilted up 20 degrees has pitch -20.
    "robotToCamera": {"x": 0.0, "y": 0.0, "z": 0.3, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
    # Camera calibration. Empty fx means "not calibrated": an estimate from
    # fallbackFovDeg is used and the camera is flagged uncalibrated.
    "intrinsics": {"fx": 0.0, "fy": 0.0, "cx": 0.0, "cy": 0.0, "dist": [0, 0, 0, 0, 0],
                   "width": 0, "height": 0, "rms": 0.0},
    "fallbackFovDeg": 70.0,
    # Debug stream to the UI (only costs CPU while someone is watching).
    "streamScale": 0.5,
    "streamQuality": 60,
    "streamMaxFps": 15,
}

DEFAULTS: dict[str, Any] = {
    "networktables": {
        "mode": "team",  # "team" (systemcore/roboRIO at 10.TE.AM.2) or "address"
        "team": 9520,
        "address": "10.95.20.2",
        "port": 5810,
        "clientName": "minipc-vision",
        "rootTable": "MiniPCVision",
    },
    "server": {"host": "0.0.0.0", "port": 5800},
    "field": {
        "layout": "k2026RebuiltWelded",  # any AprilTagField name, or "custom"
        "customLayoutPath": "",
        "tagSize": 0.1651,  # outer black square edge, meters (6.5 in)
    },
    "detector": {
        "family": "tag36h11",
        "numThreads": 2,
        "quadDecimate": 2.0,
        "quadSigma": 0.0,
        "refineEdges": True,
        "decodeSharpening": 0.25,
        "maxHamming": 0,
        "minDecisionMargin": 35.0,
        "minClusterPixels": 5,
        "criticalAngleDeg": 45.0,
        "maxLineFitMSE": 10.0,
        "minWhiteBlackDiff": 5,
        "allowedTagIds": [],  # empty = all tags
    },
    "pose": {
        "multiTag": True,
        "maxAmbiguity": 0.2,
        "maxSingleTagDistance": 4.0,
        "maxMultiTagDistance": 7.0,
        "fieldMargin": 0.5,  # reject poses this far outside the field
        "maxHeightError": 0.75,  # reject poses whose robot z is this far from 0
    },
    "cameras": [],  # filled below: the four corner cameras
}


def _corner_camera(name: str, device: str, x: float, y: float, yaw: float) -> dict[str, Any]:
    cam = copy.deepcopy(DEFAULT_CAMERA)
    cam["name"] = name
    cam["device"] = device
    # Placeholder mount (measure the real one in Vision-ui): on the frame corner,
    # facing out along the diagonal, tilted up 15 degrees (pitch -15).
    cam["robotToCamera"] = {"x": x, "y": y, "z": 0.45, "roll": 0.0, "pitch": -15.0, "yaw": yaw}
    cam["fallbackFovDeg"] = 100.0  # 100 degree horizontal FOV lenses
    return cam


# Four 100 degree cameras, one on each corner of the robot facing out, so the
# tags are seen in every direction. Set the real device paths in Vision-ui.
DEFAULTS["cameras"] = [
    _corner_camera("front-left", "0", 0.30, 0.30, 45.0),
    _corner_camera("front-right", "1", 0.30, -0.30, -45.0),
    _corner_camera("back-left", "2", -0.30, 0.30, 135.0),
    _corner_camera("back-right", "3", -0.30, -0.30, -135.0),
]

_NAME_RE = re.compile(r"^[A-Za-z0-9_-]{1,32}$")


def _merge(defaults: Any, value: Any) -> Any:
    """Fill keys missing from value with defaults (recursively)."""
    if isinstance(defaults, dict) and isinstance(value, dict):
        out = {k: _merge(v, value.get(k, v)) if k in value else copy.deepcopy(v)
               for k, v in defaults.items()}
        for k, v in value.items():
            if k not in out:
                out[k] = v
        return out
    return value


def normalize(cfg: dict[str, Any]) -> dict[str, Any]:
    """Merge with defaults and check the values the service depends on."""
    cfg = _merge(DEFAULTS, cfg)
    cams = cfg.get("cameras") or []
    if not isinstance(cams, list):
        raise ValueError("cameras must be a list")
    cfg["cameras"] = [_merge(DEFAULT_CAMERA, c) for c in cams]
    names = set()
    for cam in cfg["cameras"]:
        name = str(cam["name"])
        if not _NAME_RE.match(name):
            raise ValueError(f"camera name '{name}' must be 1-32 letters, digits, - or _")
        if name in names:
            raise ValueError(f"duplicate camera name '{name}'")
        names.add(name)
        if int(cam["rotation"]) not in (0, 90, 180, 270):
            raise ValueError("rotation must be 0, 90, 180 or 270")
        for key in ("width", "height", "fps"):
            if int(cam[key]) <= 0:
                raise ValueError(f"{name}: {key} must be positive")
        dist = cam["intrinsics"].get("dist") or []
        cam["intrinsics"]["dist"] = [float(x) for x in dist]
    if cfg["networktables"]["mode"] not in ("team", "address"):
        raise ValueError("networktables.mode must be 'team' or 'address'")
    if float(cfg["field"]["tagSize"]) <= 0:
        raise ValueError("field.tagSize must be positive")
    cfg["detector"]["allowedTagIds"] = [int(x) for x in cfg["detector"]["allowedTagIds"]]
    return cfg


class ConfigStore:
    """Thread-safe holder for the settings, with change listeners."""

    def __init__(self, path: str, normalize_fn: Callable[[dict], dict] | None = None,
                 defaults: dict | None = None):
        self.path = path
        self._normalize = normalize_fn or normalize
        self._defaults = defaults or DEFAULTS
        self._lock = threading.RLock()
        self._listeners: list[Callable[[dict, dict], None]] = []
        self._cfg = self._load()

    def _load(self) -> dict[str, Any]:
        if os.path.exists(self.path):
            with open(self.path, encoding="utf-8") as f:
                cfg = self._normalize(json.load(f))
        else:
            cfg = self._normalize(copy.deepcopy(self._defaults))
        self._write(cfg)
        return cfg

    def _write(self, cfg: dict[str, Any]) -> None:
        os.makedirs(os.path.dirname(os.path.abspath(self.path)), exist_ok=True)
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(cfg, f, indent=2)
        os.replace(tmp, self.path)  # atomic: a power cut never leaves half a file

    def get(self) -> dict[str, Any]:
        with self._lock:
            return copy.deepcopy(self._cfg)

    def camera(self, name: str) -> dict[str, Any] | None:
        with self._lock:
            for cam in self._cfg["cameras"]:
                if cam["name"] == name:
                    return copy.deepcopy(cam)
        return None

    def set(self, new_cfg: dict[str, Any]) -> dict[str, Any]:
        cfg = self._normalize(new_cfg)
        with self._lock:
            old = self._cfg
            self._cfg = cfg
            self._write(cfg)
            listeners = list(self._listeners)
        for fn in listeners:
            fn(copy.deepcopy(old), copy.deepcopy(cfg))
        return copy.deepcopy(cfg)

    def update_camera(self, name: str, changes: dict[str, Any]) -> dict[str, Any]:
        cfg = self.get()
        for cam in cfg["cameras"]:
            if cam["name"] == name:
                cam.update(changes)
                return self.set(cfg)
        raise KeyError(name)

    def on_change(self, fn: Callable[[dict, dict], None]) -> None:
        with self._lock:
            self._listeners.append(fn)
