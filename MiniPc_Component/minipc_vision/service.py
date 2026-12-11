"""Owns the workers and reacts to settings changes."""

from __future__ import annotations

import logging
import threading
import time

from .config import ConfigStore
from .detector import TagPipeline, load_field_layout
from .geometry import transform_from_dict
from .nt_publisher import NtPublisher
from .worker import CameraWorker

log = logging.getLogger(__name__)


class VisionService:
    kind = "minipc"
    features: list[str] = []

    def __init__(self, store: ConfigStore):
        self.store = store
        self.nt = NtPublisher()
        self.workers: dict[str, CameraWorker] = {}
        self._lock = threading.RLock()
        self._layout = None
        self._layout_key = None
        self.field_error = ""
        self.started = time.time()
        self._running = False

    def start(self) -> None:
        cfg = self.store.get()
        self._running = True
        self.nt.configure(cfg["networktables"], self.tag_camera_names(cfg))
        with self._lock:
            for cam in cfg["cameras"]:
                self._start_worker(cfg, cam)
        self.store.on_change(self._on_change)
        threading.Thread(target=self._heartbeat, name="heartbeat", daemon=True).start()

    def stop(self) -> None:
        self._running = False
        with self._lock:
            for w in self.workers.values():
                w.stop()
            self.workers.clear()

    # -- helpers --
    def layout(self, cfg: dict):
        key = (cfg["field"]["layout"], cfg["field"]["customLayoutPath"])
        if key != self._layout_key:
            try:
                self._layout = load_field_layout(cfg["field"])
                self.field_error = ""
            except Exception as e:  # bad custom path: keep the last good layout
                self.field_error = f"could not load field layout: {e}"
                log.error(self.field_error)
                if self._layout is None:
                    self._layout = load_field_layout({"layout": "kDefaultField", "customLayoutPath": ""})
            self._layout_key = key
        return self._layout

    def tag_camera_names(self, cfg: dict) -> list[str]:
        """Names that get AprilTag topics in NT (subclasses add their own)."""
        return [c["name"] for c in cfg["cameras"]]

    def _pipeline(self, cfg: dict, cam: dict) -> TagPipeline:
        return TagPipeline(cfg, cam, self.layout(cfg), transform_from_dict(cam["robotToCamera"]))

    def _start_worker(self, cfg: dict, cam: dict) -> None:
        w = CameraWorker(cam, self._pipeline(cfg, cam), self.nt)
        w.start()
        self.workers[cam["name"]] = w

    def _on_change(self, old: dict, new: dict) -> None:
        names_old = self.tag_camera_names(old)
        names_new = self.tag_camera_names(new)
        if old["networktables"] != new["networktables"] or names_old != names_new:
            self.nt.configure(new["networktables"], names_new)
        names_new = [c["name"] for c in new["cameras"]]
        with self._lock:
            for name in list(self.workers):
                if name not in names_new:
                    self.workers.pop(name).stop()
            for cam in new["cameras"]:
                w = self.workers.get(cam["name"])
                if w is None:
                    self._start_worker(new, cam)
                else:
                    w.apply(cam, self._pipeline(new, cam))

    def _heartbeat(self) -> None:
        while self._running:
            self.nt.tick()
            with self._lock:
                for w in self.workers.values():
                    w.status()  # also pushes connected/fps to NT
            self.heartbeat_extra()
            time.sleep(0.5)

    def heartbeat_extra(self) -> None:
        """Subclasses push their own health topics here (every 0.5 s)."""

    def status(self) -> dict:
        with self._lock:
            cams = [w.status() for w in self.workers.values()]
        return {
            "uptime": round(time.time() - self.started),
            "nt": {"connected": self.nt.connected(), "connections": self.nt.connection_info()},
            "fieldError": self.field_error,
            "cameras": cams,
        }

    def worker(self, name: str) -> CameraWorker | None:
        with self._lock:
            return self.workers.get(name)
