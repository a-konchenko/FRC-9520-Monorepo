"""Depth camera loop: grab -> AprilTags (optional) -> YOLO game pieces -> obstacles -> NT."""

from __future__ import annotations

import logging
import math
import os
import threading
import time

import cv2
import numpy as np
from wpimath.geometry import Pose3d, Rotation3d, Transform3d, Translation3d

from minipc_vision.detector import FrameResult, TagPipeline, result_to_json
from minipc_vision.geometry import transform_from_dict
from minipc_vision.nt_publisher import NtPublisher

from . import depth_camera, obstacles
from .gamepiece import YoloDetector, locate
from .geometry3d import colorize_depth, depth_points, fit_floor, to_robot
from .nt_depth import DepthTopics

log = logging.getLogger(__name__)

REOPEN_KEYS = ("enabled", "backend", "serial", "zedResolution", "zedDepthMode", "width", "height", "fps",
               "minDepth", "maxDepth")
MODEL_KEYS = ("model", "imgsz", "half")
VIEWS = ("color", "depth", "map")


class DepthWorker:
    def __init__(self, cfg: dict, layout, nt: NtPublisher, topics: DepthTopics, base_dir: str):
        self.base_dir = base_dir
        self.nt = nt
        self.topics = topics
        self.full_cfg = cfg
        self.cfg = cfg["depth"]
        self.layout = layout
        self.cam: depth_camera.DepthCamera | None = None
        self.detector: YoloDetector | None = None
        self._reopen = True
        self._reload_model = True
        self._running = False
        self._thread = None
        self._lock = threading.Lock()
        # results / stats
        self.connected = False
        self.error = ""
        self.model_error = ""
        self.fps = 0.0
        self.latency_ms = 0.0
        self.timing: dict = {}
        self.frames = 0
        self.pieces = []
        self.obst = obstacles.ObstacleResult()
        self.tag_result = FrameResult()
        self.tags_json: dict = {"tags": [], "pose": None, "rejected": ""}
        self.last_frame: depth_camera.DepthFrame | None = None
        self.floor_result: dict | None = None
        # streams
        self._cv = threading.Condition()
        self._jpeg = {v: None for v in VIEWS}
        self._jpeg_seq = {v: 0 for v in VIEWS}
        self._viewers = {v: 0 for v in VIEWS}
        self._last_stream = 0.0
        self._tag_pipeline: TagPipeline | None = None
        self._tag_pipeline_key = None

    # ------------------------------------------------------------ lifecycle
    def start(self) -> None:
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="depth", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=5)
        self._close()
        with self._cv:
            self._cv.notify_all()

    def apply(self, cfg: dict, layout) -> None:
        new = cfg["depth"]
        with self._lock:
            if any(new[k] != self.cfg[k] for k in REOPEN_KEYS):
                self._reopen = True
            if any(new["gamePieces"][k] != self.cfg["gamePieces"][k] for k in MODEL_KEYS) or \
                    new["gamePieces"]["enabled"] != self.cfg["gamePieces"]["enabled"]:
                self._reload_model = True
            self.full_cfg, self.cfg, self.layout = cfg, new, layout
            self._tag_pipeline_key = None  # rebuild with the new settings

    def _close(self) -> None:
        if self.cam:
            try:
                self.cam.close()
            except Exception:
                log.exception("depth camera close")
        self.cam = None
        self.connected = False

    # ---------------------------------------------------------------- loop
    def _loop(self) -> None:
        seq, fps_t, fps_n = 0, time.monotonic(), 0
        while self._running:
            with self._lock:
                cfg, full = self.cfg, self.full_cfg
                reopen, reload_model = self._reopen, self._reload_model
                self._reopen = self._reload_model = False
            if reopen:
                self._close()
            if not cfg["enabled"]:
                self.error = "disabled"
                time.sleep(0.3)
                continue
            if reload_model:
                self._load_model(cfg)
            if self.cam is None and not self._open(cfg):
                time.sleep(2.0)
                continue
            try:
                frame = self.cam.grab()
            except Exception as e:
                self.error = f"grab failed: {e}"
                log.exception("depth grab")
                self._close()
                continue
            if frame is None:
                continue
            seq += 1
            self._process(seq, frame, cfg, full)
            fps_n += 1
            now = time.monotonic()
            if now - fps_t >= 1.0:
                self.fps = fps_n / (now - fps_t)
                fps_t, fps_n = now, 0

    def _open(self, cfg: dict) -> bool:
        try:
            cam = depth_camera.create(cfg)
            cam.open()
        except Exception as e:
            self.error = str(e)
            self.connected = False
            log.error("depth camera (%s): %s", cfg["backend"], e)
            return False
        self.cam, self.connected, self.error = cam, True, ""
        log.info("depth camera open: %s", cam.info)
        return True

    def _load_model(self, cfg: dict) -> None:
        self.detector, self.model_error = None, ""
        if not cfg["gamePieces"]["enabled"]:
            return
        try:
            self.detector = YoloDetector(cfg["gamePieces"], self.base_dir)
        except Exception as e:
            self.model_error = str(e)
            log.error("game piece model: %s", e)

    def _tag_cam_cfg(self, cfg: dict, frame: depth_camera.DepthFrame) -> dict:
        h, w = frame.color.shape[:2]
        K = frame.K
        return {"name": cfg["name"], "fallbackFovDeg": 70.0,
                "intrinsics": {"fx": K[0, 0], "fy": K[1, 1], "cx": K[0, 2], "cy": K[1, 2],
                               "dist": [float(x) for x in frame.dist.reshape(-1)], "width": w, "height": h}}

    def _process(self, seq: int, frame: depth_camera.DepthFrame, cfg: dict, full: dict) -> None:
        t0 = time.monotonic()
        timing = {}
        gray = cv2.cvtColor(frame.color, cv2.COLOR_BGR2GRAY)
        tag_result = FrameResult()
        if cfg["apriltags"]:
            key = (frame.K.tobytes(), frame.color.shape)
            if self._tag_pipeline_key != key:
                self._tag_pipeline = TagPipeline(full, self._tag_cam_cfg(cfg, frame), self.layout,
                                                 transform_from_dict(cfg["robotToCamera"]))
                self._tag_pipeline_key = key
            tag_result = self._tag_pipeline.process(gray)
            timing["tagsMs"] = round((time.monotonic() - t0) * 1000, 1)

        t1 = time.monotonic()
        gp = cfg["gamePieces"]
        names = gp["classNames"] or (self.detector.names if self.detector else [])
        pieces = self.pieces
        if self.detector and seq % gp["everyNFrames"] == 0:
            try:
                dets = self.detector.detect(frame.color)
                pieces = locate(dets, frame.depth, frame.K, cfg["robotToCamera"], gp, names)
                self.model_error = ""
            except Exception as e:
                self.model_error = f"inference failed: {e}"
                log.exception("YOLO")
                pieces = []
            timing["yoloMs"] = round((time.monotonic() - t1) * 1000, 1)
        elif not self.detector:
            pieces = []

        t2 = time.monotonic()
        obst = None
        ob = cfg["obstacles"]
        if ob["enabled"]:
            mask = None
            if ob["ignoreGamePieces"] and pieces:
                mask = np.zeros(frame.depth.shape, bool)
                for g in pieces:
                    x1, y1, x2, y2 = g.box
                    mask[max(0, y1):y2, max(0, x1):x2] = True
            pts, _, _ = depth_points(frame.depth, frame.K, ob["pixelStride"], mask,
                                     float(cfg["minDepth"]), float(cfg["maxDepth"]))
            pts_r = to_robot(pts, cfg["robotToCamera"])
            hfov = math.degrees(2 * math.atan(frame.color.shape[1] / 2 / frame.K[0, 0]))
            obst = obstacles.compute(pts_r, ob, float(cfg["robotToCamera"]["yaw"]), hfov)
            timing["obstaclesMs"] = round((time.monotonic() - t2) * 1000, 1)

        now = time.monotonic()
        self.latency_ms = (now - frame.grabbed) * 1000
        if cfg["apriltags"]:
            self.nt.publish(cfg["name"], seq, tag_result, self.latency_ms)
        self.topics.publish(seq, self.latency_ms, names, pieces, obst, float(ob["maxRange"]))
        self.pieces, self.tag_result, self.timing = pieces, tag_result, timing
        self.tags_json = result_to_json(tag_result)
        if obst is not None:
            self.obst = obst
        self.last_frame = frame
        self.frames += 1
        self._stream(frame, cfg, names)

    # ------------------------------------------------------------- streams
    def _stream(self, frame, cfg, names) -> None:
        now = time.monotonic()
        if not any(self._viewers.values()) or now - self._last_stream < 1.0 / max(1, int(cfg["streamMaxFps"])):
            return
        self._last_stream = now
        imgs = {}
        if self._viewers["color"]:
            img = frame.color.copy()
            for t in self.tag_result.tags:
                cv2.polylines(img, [t.corners.astype(np.int32)], True, (0, 255, 0), 2)
                c = t.corners.mean(axis=0).astype(int)
                cv2.putText(img, str(t.id), tuple(c), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
            for g in self.pieces:
                x1, y1, x2, y2 = g.box
                cv2.rectangle(img, (x1, y1), (x2, y2), (0, 165, 255), 2)
                _text(img, f"{g.name} {g.conf:.2f} {g.distance:.2f}m {g.angle:.0f}deg", (x1, max(15, y1 - 6)))
            _text(img, f"{self.fps:.0f} fps {self.latency_ms:.0f} ms", (10, 25))
            imgs["color"] = img
        if self._viewers["depth"]:
            imgs["depth"] = colorize_depth(frame.depth, float(cfg["maxDepth"]))
        if self._viewers["map"]:
            imgs["map"] = obstacles.render_map(self.obst, cfg["obstacles"], self.pieces)
        scale = float(cfg["streamScale"])
        for view, img in imgs.items():
            if view != "map" and 0 < scale < 1:
                img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, int(cfg["streamQuality"])])
            if ok:
                with self._cv:
                    self._jpeg[view] = buf.tobytes()
                    self._jpeg_seq[view] += 1
                    self._cv.notify_all()

    def stream(self, view: str):
        if view not in VIEWS:
            raise ValueError(f"view must be one of {VIEWS}")
        self._viewers[view] += 1
        last = -1
        try:
            while self._running:
                with self._cv:
                    self._cv.wait_for(lambda: self._jpeg_seq[view] != last or not self._running, timeout=2.0)
                    if self._jpeg_seq[view] == last or self._jpeg[view] is None:
                        continue
                    last, jpeg = self._jpeg_seq[view], self._jpeg[view]
                yield jpeg
        finally:
            self._viewers[view] -= 1

    # --------------------------------------------------------- calibration
    def calibrate_floor(self) -> dict:
        """Fit the floor plane: gives camera height, pitch and roll. Robot must sit on a
        flat floor with mostly empty floor in the lower half of the view."""
        f = self.last_frame
        if f is None:
            raise RuntimeError("no depth frame yet")
        ignore = np.zeros(f.depth.shape, bool)
        ignore[: f.depth.shape[0] // 2] = True  # use only the lower half (floor), not walls/robots
        pts, _, _ = depth_points(f.depth, f.K, 2, ignore, float(self.cfg["minDepth"]), 4.0)
        res = fit_floor(pts)
        self.floor_result = res
        return res

    def calibrate_from_tags(self, robot_x: float, robot_y: float, heading_deg: float) -> dict:
        """Full robot->camera transform from AprilTags, with the robot at a known field pose."""
        p = self.tag_result.pose
        if p is None:
            raise RuntimeError("no AprilTag pose right now (enable apriltags and show the camera field tags)")
        robot = Pose3d(Translation3d(robot_x, robot_y, 0), Rotation3d(0, 0, math.radians(heading_deg)))
        tr = Transform3d(robot, p.camera_pose)
        r = tr.rotation()
        return {"x": tr.X(), "y": tr.Y(), "z": tr.Z(), "roll": math.degrees(r.X()),
                "pitch": math.degrees(r.Y()), "yaw": math.degrees(r.Z()),
                "tagIds": p.tag_ids, "reprojError": p.reprojection_error}

    def capture(self) -> str:
        f = self.last_frame
        if f is None:
            raise RuntimeError("no frame yet")
        d = self.cfg["gamePieces"]["captureDir"]
        if not os.path.isabs(d):
            d = os.path.join(self.base_dir, d)
        os.makedirs(d, exist_ok=True)
        path = os.path.join(d, time.strftime("%Y%m%d-%H%M%S-") + f"{int(time.time() * 1000) % 1000:03d}.jpg")
        cv2.imwrite(path, f.color)
        return path

    # -------------------------------------------------------------- status
    def status(self) -> dict:
        self.topics.status(self.connected, self.fps)
        o = self.obst
        f = self.last_frame
        return {
            "name": self.cfg["name"], "enabled": self.cfg["enabled"], "backend": self.cfg["backend"],
            "connected": self.connected, "error": self.error, "modelError": self.model_error,
            "info": self.cam.info if self.cam else {},
            "factoryIntrinsics": self.cam.factory_intrinsics() if self.cam else None,
            "resolution": list(f.color.shape[1::-1]) if f is not None else None,
            "fps": round(self.fps, 1), "latencyMs": round(self.latency_ms, 1), "timing": self.timing,
            "frames": self.frames,
            "classes": self.cfg["gamePieces"]["classNames"] or (self.detector.names if self.detector else []),
            "pieces": [{"cls": g.cls, "name": g.name, "conf": round(g.conf, 2), "x": round(g.x, 3),
                        "y": round(g.y, 3), "z": round(g.z, 3), "distance": round(g.distance, 3),
                        "angle": round(g.angle, 1)} for g in self.pieces],
            "obstacles": [{"minX": round(b.min_x, 2), "minY": round(b.min_y, 2), "maxX": round(b.max_x, 2),
                           "maxY": round(b.max_y, 2), "height": round(b.height, 2),
                           "distance": round(b.distance, 2)} for b in o.obstacles],
            "sectors": [round(s, 2) for s in o.sectors], "sectorAngles": [round(a, 1) for a in o.sector_angles],
            "nearest": round(o.nearest, 2) if math.isfinite(o.nearest) else None,
            "tags": self.tags_json,
            "floor": self.floor_result,
        }


def _text(img, s, org):
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3)
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
