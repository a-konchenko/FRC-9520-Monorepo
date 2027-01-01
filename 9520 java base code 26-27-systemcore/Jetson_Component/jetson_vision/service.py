"""Jetson service = the vision_common AprilTag service + the depth camera worker."""

from __future__ import annotations

import os

from vision_common.service import VisionService

from .depth_worker import DepthWorker
from .nt_depth import DepthTopics

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class JetsonService(VisionService):
    kind = "jetson"
    features = ["depth"]

    def __init__(self, store):
        super().__init__(store)
        self.topics = DepthTopics()
        self.depth: DepthWorker | None = None
        # (Re)create depth topics whenever NT is (re)configured.
        self.nt.on_configure(lambda inst, root: self.topics.configure(inst, root, self.store.get()["depth"]["name"]))

    def tag_camera_names(self, cfg: dict) -> list[str]:
        names = super().tag_camera_names(cfg)
        d = cfg.get("depth", {})
        if d.get("enabled") and d.get("apriltags"):
            names.append(d["name"])
        return names

    def start(self) -> None:
        super().start()
        cfg = self.store.get()
        self.depth = DepthWorker(cfg, self.layout(cfg), self.nt, self.topics, BASE_DIR)
        self.depth.start()

    def stop(self) -> None:
        if self.depth:
            self.depth.stop()
        super().stop()

    def _on_change(self, old: dict, new: dict) -> None:
        if old["depth"]["name"] != new["depth"]["name"] and old["networktables"] == new["networktables"] \
                and self.tag_camera_names(old) == self.tag_camera_names(new):
            self.nt.configure(new["networktables"], self.tag_camera_names(new))  # rename depth topics
        super()._on_change(old, new)
        if self.depth:
            self.depth.apply(new, self.layout(new))

    def heartbeat_extra(self) -> None:
        if self.depth:
            st = self.depth.status()  # also pushes the depth status topics
            self.nt.camera_status(st["name"], st["connected"], True, st["fps"])

    def status(self) -> dict:
        st = super().status()
        st["depth"] = self.depth.status() if self.depth else None
        return st
