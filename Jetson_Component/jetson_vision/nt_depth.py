"""NetworkTables topics for the depth camera (all robot-relative, WPILib axes).

/<root>/<depth>/status/connected     boolean
/<root>/<depth>/status/fps           double
/<root>/<depth>/status/latencyMs     double   capture -> publish
/<root>/<depth>/status/heartbeat     int
/<root>/<depth>/pieces/data          double[] 7 per piece (PIECE_FIELDS), nearest first
/<root>/<depth>/pieces/classes       string[] class names, index = classId
/<root>/<depth>/obstacles/boxes      double[] 6 per obstacle (OBSTACLE_FIELDS), nearest first
/<root>/<depth>/obstacles/sectors    double[] nearest obstacle distance per slice of the view (m)
/<root>/<depth>/obstacles/sectorAnglesDeg double[] slice center angles, robot frame
/<root>/<depth>/obstacles/nearest    double   nearest obstacle distance (maxRange if none)

If the depth camera also runs AprilTags, its pose topics (botpose, robotPose,
targets, ...) are published at /<root>/<depth>/ like any other tag camera.
"""

from __future__ import annotations

import math
import threading

import ntcore

PIECE_FIELDS = ["classId", "confidence", "x", "y", "z", "distance", "angleDeg"]
OBSTACLE_FIELDS = ["minX", "minY", "maxX", "maxY", "height", "distance"]


class DepthTopics:
    def __init__(self):
        self._lock = threading.Lock()
        self._t = None
        self.name = "depth"

    def configure(self, inst: ntcore.NetworkTableInstance, root: ntcore.NetworkTable, name: str) -> None:
        fast = ntcore.PubSubOptions(keepDuplicates=True, periodic=0.01)
        t = root.getSubTable(name)
        s, p, o = t.getSubTable("status"), t.getSubTable("pieces"), t.getSubTable("obstacles")
        pubs = {
            "connected": s.getBooleanTopic("connected").publish(),
            "fps": s.getDoubleTopic("fps").publish(),
            "latency": s.getDoubleTopic("latencyMs").publish(fast),
            "heartbeat": s.getIntegerTopic("heartbeat").publish(fast),
            "pieces": p.getDoubleArrayTopic("data").publish(fast),
            "classes": p.getStringArrayTopic("classes").publish(),
            "pieceFields": p.getStringArrayTopic("fields").publish(),
            "boxes": o.getDoubleArrayTopic("boxes").publish(fast),
            "boxFields": o.getStringArrayTopic("fields").publish(),
            "sectors": o.getDoubleArrayTopic("sectors").publish(fast),
            "angles": o.getDoubleArrayTopic("sectorAnglesDeg").publish(),
            "nearest": o.getDoubleTopic("nearest").publish(fast),
        }
        pubs["pieceFields"].set(PIECE_FIELDS)
        pubs["boxFields"].set(OBSTACLE_FIELDS)
        with self._lock:
            self._t, self.name, self._inst = pubs, name, inst

    def status(self, connected: bool, fps: float) -> None:
        with self._lock:
            if self._t:
                self._t["connected"].set(connected)
                self._t["fps"].set(fps)

    def publish(self, seq: int, latency_ms: float, classes: list[str], pieces, obstacles, max_range: float) -> None:
        with self._lock:
            t = self._t
            if t is None:
                return
            t["heartbeat"].set(seq)
            t["latency"].set(latency_ms)
            t["classes"].set(classes)
            data: list[float] = []
            for g in pieces:
                data += [g.cls, g.conf, g.x, g.y, g.z, g.distance, g.angle]
            t["pieces"].set(data)
            if obstacles is not None:
                boxes: list[float] = []
                for b in obstacles.obstacles:
                    boxes += [b.min_x, b.min_y, b.max_x, b.max_y, b.height, b.distance]
                t["boxes"].set(boxes)
                t["sectors"].set(obstacles.sectors)
                t["angles"].set(obstacles.sector_angles)
                t["nearest"].set(obstacles.nearest if math.isfinite(obstacles.nearest) else max_range)
            inst = self._inst
        inst.flush()
