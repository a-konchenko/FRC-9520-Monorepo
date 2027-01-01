"""Camera capture: one thread per camera that always holds the newest frame."""

from __future__ import annotations

import glob
import logging
import os
import platform
import threading
import time

import cv2
import numpy as np

log = logging.getLogger(__name__)

# Settings that need the camera closed and reopened to change.
REOPEN_KEYS = ("device", "width", "height", "fps", "fourcc")
# Settings that can be changed on a running camera.
LIVE_KEYS = ("autoExposure", "exposure", "gain", "brightness")

_ROTATE = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_COUNTERCLOCKWISE}


def list_devices() -> list[dict]:
    """Cameras the OS knows about. Stable by-id paths survive USB re-plugging."""
    out = []
    for path in sorted(glob.glob("/dev/v4l/by-id/*")):
        out.append({"device": path, "label": os.path.basename(path), "target": os.path.realpath(path)})
    for path in sorted(glob.glob("/dev/video*")):
        name = path
        try:
            with open(f"/sys/class/video4linux/{os.path.basename(path)}/name", encoding="utf-8") as f:
                name = f"{path} ({f.read().strip()})"
        except OSError:
            pass
        out.append({"device": path, "label": name, "target": path})
    if not out:  # macOS / Windows development: just offer indexes
        out = [{"device": str(i), "label": f"camera index {i}", "target": str(i)} for i in range(4)]
    return out


class Camera:
    def __init__(self, cam_cfg: dict):
        self.cfg = dict(cam_cfg)
        self._cap: cv2.VideoCapture | None = None
        self._lock = threading.Condition()
        self._frame: np.ndarray | None = None
        self._frame_time = 0.0  # time.monotonic() when the frame was grabbed
        self._seq = 0
        self._running = False
        self._thread: threading.Thread | None = None
        self.connected = False
        self.error = ""
        self.actual = {}

    # -- lifecycle --
    def start(self) -> None:
        self._running = True
        self._thread = threading.Thread(target=self._loop, name=f"cam-{self.cfg['name']}", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=3)
        self._close()

    def needs_reopen(self, new_cfg: dict) -> bool:
        return any(self.cfg.get(k) != new_cfg.get(k) for k in REOPEN_KEYS)

    def update_live(self, new_cfg: dict) -> None:
        changed = any(self.cfg.get(k) != new_cfg.get(k) for k in LIVE_KEYS)
        self.cfg = dict(new_cfg)
        if changed and self._cap is not None:
            self._apply_controls()

    # -- frames --
    def latest(self, after_seq: int, timeout: float = 1.0) -> tuple[int, np.ndarray | None, float]:
        """Wait for a frame newer than after_seq. Returns (seq, frame, grab_time)."""
        with self._lock:
            self._lock.wait_for(lambda: self._seq != after_seq or not self._running, timeout=timeout)
            return self._seq, self._frame, self._frame_time

    def _loop(self) -> None:
        while self._running:
            if self._cap is None and not self._open():
                time.sleep(1.0)
                continue
            frame = None
            if self._cap.grab():
                t = time.monotonic()  # as close to exposure as we can get
                ok, frame = self._cap.retrieve()
                if not ok:
                    frame = None
            if frame is None:
                self.error = "frame grab failed (unplugged?)"
                log.warning("%s: %s", self.cfg["name"], self.error)
                self._close()
                time.sleep(0.5)
                continue
            rot = int(self.cfg.get("rotation", 0))
            if rot in _ROTATE:
                frame = cv2.rotate(frame, _ROTATE[rot])
            with self._lock:
                self._frame, self._frame_time = frame, t
                self._seq += 1
                self._lock.notify_all()
        with self._lock:
            self._lock.notify_all()

    def _open(self) -> bool:
        dev = str(self.cfg["device"])
        src: int | str = int(dev) if dev.isdigit() else dev
        backend = cv2.CAP_V4L2 if platform.system() == "Linux" else cv2.CAP_ANY
        cap = cv2.VideoCapture(src, backend)
        if not cap.isOpened():
            self.error = f"cannot open {dev}"
            self.connected = False
            return False
        fourcc = str(self.cfg.get("fourcc") or "")
        if len(fourcc) == 4:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(self.cfg["width"]))
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(self.cfg["height"]))
        cap.set(cv2.CAP_PROP_FPS, int(self.cfg["fps"]))
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # never queue stale frames
        self._cap = cap
        self._apply_controls()
        self.actual = {
            "width": int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
            "height": int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
            "fps": cap.get(cv2.CAP_PROP_FPS),
        }
        self.connected = True
        self.error = ""
        log.info("%s: opened %s at %s", self.cfg["name"], dev, self.actual)
        return True

    def _apply_controls(self) -> None:
        cap = self._cap
        if cap is None:
            return
        # V4L2: 1 = manual exposure, 3 = aperture priority (auto).
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 3 if self.cfg["autoExposure"] else 1)
        if not self.cfg["autoExposure"]:
            cap.set(cv2.CAP_PROP_EXPOSURE, float(self.cfg["exposure"]))
        cap.set(cv2.CAP_PROP_GAIN, float(self.cfg["gain"]))
        if float(self.cfg["brightness"]) >= 0:
            cap.set(cv2.CAP_PROP_BRIGHTNESS, float(self.cfg["brightness"]))

    def _close(self) -> None:
        if self._cap is not None:
            self._cap.release()
        self._cap = None
        self.connected = False
