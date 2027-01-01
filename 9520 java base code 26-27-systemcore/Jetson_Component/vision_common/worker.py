"""One worker per camera: grab -> detect -> solve -> publish, plus the debug stream."""

from __future__ import annotations

import logging
import threading
import time

import cv2
import numpy as np

from .calibration import Calibrator
from .camera import Camera
from .detector import FrameResult, TagPipeline, result_to_json
from .nt_publisher import NtPublisher

log = logging.getLogger(__name__)


class CameraWorker:
    def __init__(self, cam_cfg: dict, pipeline: TagPipeline, nt: NtPublisher):
        self.name = cam_cfg["name"]
        self.cfg = cam_cfg
        self.camera = Camera(cam_cfg)
        self.nt = nt
        self._pipeline = pipeline
        self._running = False
        self._thread: threading.Thread | None = None
        # stats
        self.fps = 0.0
        self.latency_ms = 0.0
        self.process_ms = 0.0
        self.frames = 0
        self.last_result: dict = {"tags": [], "pose": None, "rejected": ""}
        self.pipeline_error = ""
        # debug stream
        self._stream_cv = threading.Condition()
        self._jpeg: bytes | None = None
        self._jpeg_seq = 0
        self._viewers = 0
        self._last_stream = 0.0
        self._last_gray: np.ndarray | None = None
        self.calibrator: Calibrator | None = None

    # -- lifecycle --
    def start(self) -> None:
        self._running = True
        if self.cfg["enabled"]:
            self.camera.start()
        self._thread = threading.Thread(target=self._loop, name=f"vision-{self.name}", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        self.camera.stop()
        if self._thread:
            self._thread.join(timeout=3)
        with self._stream_cv:
            self._stream_cv.notify_all()

    def apply(self, cam_cfg: dict, pipeline: TagPipeline) -> None:
        """New settings. Reopens the camera only when the video mode changed."""
        self._pipeline = pipeline
        if cam_cfg["enabled"] != self.cfg["enabled"] or self.camera.needs_reopen(cam_cfg):
            self.camera.stop()
            self.camera = Camera(cam_cfg)
            if cam_cfg["enabled"]:
                self.camera.start()
        else:
            self.camera.update_live(cam_cfg)
        self.cfg = cam_cfg

    # -- main loop --
    def _loop(self) -> None:
        seq = 0
        fps_t, fps_n = time.monotonic(), 0
        while self._running:
            cam = self.camera
            if not self.cfg["enabled"]:
                time.sleep(0.2)
                continue
            new_seq, frame, grabbed = cam.latest(seq, timeout=0.5)
            if frame is None or new_seq == seq:
                self.fps = 0.0 if time.monotonic() - fps_t > 1.5 else self.fps
                continue
            seq = new_seq
            t0 = time.monotonic()
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
            try:
                result = self._pipeline.process(gray)
                self.pipeline_error = ""
            except Exception as e:  # keep running; show the problem in the UI
                result = FrameResult(rejected_reason="pipeline error")
                if str(e) != self.pipeline_error:
                    log.exception("%s: pipeline error", self.name)
                self.pipeline_error = str(e)
            now = time.monotonic()
            self.process_ms = (now - t0) * 1000
            self.latency_ms = (now - grabbed) * 1000
            self.nt.publish(self.name, seq, result, self.latency_ms)
            self.last_result = result_to_json(result)
            self.frames += 1
            fps_n += 1
            if now - fps_t >= 1.0:
                self.fps = fps_n / (now - fps_t)
                fps_t, fps_n = now, 0
            self._last_gray = gray
            if self._viewers > 0 and now - self._last_stream >= 1.0 / max(1, int(self.cfg["streamMaxFps"])):
                self._last_stream = now
                self._encode(frame, gray, result)

    # -- debug stream --
    def _encode(self, frame: np.ndarray, gray: np.ndarray, result: FrameResult) -> None:
        img = frame.copy() if frame.ndim == 3 else cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
        if self.calibrator:
            self.calibrator.draw(img, gray)
            _label(img, f"CALIBRATING  snapshots: {self.calibrator.count}", 0, (0, 200, 255))
        else:
            for t in result.tags:
                pts = t.corners.astype(np.int32)
                used = result.pose is not None and t.id in result.pose.tag_ids
                color = (0, 255, 0) if used else (0, 180, 255)
                cv2.polylines(img, [pts], True, color, 2)
                cv2.circle(img, tuple(pts[0]), 4, (255, 0, 255), -1)  # corner 0 (bottom-left)
                c = pts.mean(axis=0).astype(int)
                cv2.putText(img, str(t.id), tuple(c), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
            p = result.pose
            if p:
                rp = p.robot_pose
                _label(img, f"x {rp.X():.2f}  y {rp.Y():.2f}  yaw {np.degrees(rp.rotation().Z()):.1f}  "
                            f"{'multi' if p.multi_tag else 'single'} {p.tag_ids}", 0, (0, 255, 0))
            elif result.rejected_reason:
                _label(img, f"no pose: {result.rejected_reason}", 0, (0, 180, 255))
        _label(img, f"{self.fps:.0f} fps  {self.latency_ms:.0f} ms", 1, (255, 255, 255))
        if not self._pipeline.intrinsics(gray.shape[1], gray.shape[0]).calibrated:
            _label(img, "UNCALIBRATED", 2, (0, 0, 255))
        scale = float(self.cfg["streamScale"])
        if 0 < scale < 1:
            img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, int(self.cfg["streamQuality"])])
        if ok:
            with self._stream_cv:
                self._jpeg = buf.tobytes()
                self._jpeg_seq += 1
                self._stream_cv.notify_all()

    def stream(self):
        """Generator of JPEG frames for an MJPEG response. Encodes only while watched."""
        self._viewers += 1
        last = -1
        try:
            while self._running:
                with self._stream_cv:
                    self._stream_cv.wait_for(lambda: self._jpeg_seq != last or not self._running, timeout=2.0)
                    if self._jpeg_seq == last or self._jpeg is None:
                        continue
                    last, jpeg = self._jpeg_seq, self._jpeg
                yield jpeg
        finally:
            self._viewers -= 1

    def snapshot_gray(self) -> np.ndarray | None:
        return self._last_gray

    def status(self) -> dict:
        cam = self.camera
        size = cam.actual if cam.connected else {}
        calibrated = False
        if size:
            calibrated = self._pipeline.intrinsics(*_rotated_size(size, self.cfg["rotation"])).calibrated
        self.nt.camera_status(self.name, cam.connected, calibrated, self.fps)
        return {
            "name": self.name, "enabled": self.cfg["enabled"], "connected": cam.connected,
            "error": cam.error or self.pipeline_error, "actual": size, "calibrated": calibrated,
            "fps": round(self.fps, 1), "latencyMs": round(self.latency_ms, 1),
            "processMs": round(self.process_ms, 1), "frames": self.frames,
            "result": self.last_result,
            "calibration": {"active": self.calibrator is not None,
                            "snapshots": self.calibrator.count if self.calibrator else 0},
        }


def _rotated_size(size: dict, rotation: int) -> tuple[int, int]:
    w, h = size["width"], size["height"]
    return (h, w) if int(rotation) in (90, 270) else (w, h)


def _label(img: np.ndarray, text: str, row: int, color) -> None:
    y = 28 + row * 30
    cv2.putText(img, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 0, 0), 4)
    cv2.putText(img, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.75, color, 2)
