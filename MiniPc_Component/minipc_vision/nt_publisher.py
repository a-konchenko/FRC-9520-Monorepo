"""Publishes results to the robot (SystemCore / roboRIO) over NetworkTables 4.

Topic layout (root table defaults to "MiniPCVision"):

/<root>/status/heartbeat      int      counts up every 0.5 s while the service runs
/<root>/status/cameras        string[] configured camera names
/<root>/<camera>/connected    boolean  camera is open and delivering frames
/<root>/<camera>/calibrated   boolean  false = intrinsics are a FOV guess (poses are rough)
/<root>/<camera>/heartbeat    int      counts up every processed frame
/<root>/<camera>/fps          double
/<root>/<camera>/latencyMs    double   capture -> publish
/<root>/<camera>/hasTarget    boolean
/<root>/<camera>/tagIds       int[]
/<root>/<camera>/targets      double[] TARGET_STRIDE values per tag, see TARGET_FIELDS
/<root>/<camera>/botpose      double[] BOTPOSE_FIELDS, empty when there is no accepted pose
/<root>/<camera>/robotPose    Pose3d   struct (for AdvantageScope); only updated with a pose
"""

from __future__ import annotations

import logging
import threading

import ntcore
from wpimath.geometry import Pose3d

from .detector import FrameResult
from .geometry import pose_to_list

log = logging.getLogger(__name__)

TARGET_FIELDS = ["id", "yawDeg", "pitchDeg", "areaPct", "ambiguity", "decisionMargin",
                 "camToTagX", "camToTagY", "camToTagZ", "distance"]
TARGET_STRIDE = len(TARGET_FIELDS)
BOTPOSE_FIELDS = ["x", "y", "z", "roll", "pitch", "yaw", "tagCount", "avgTagDistance",
                  "ambiguity", "latencyMs", "multiTag", "reprojErrorPx"]


class CameraTopics:
    def __init__(self, table: ntcore.NetworkTable, inst: ntcore.NetworkTableInstance):
        fast = ntcore.PubSubOptions(keepDuplicates=True, periodic=0.01)
        self.connected = table.getBooleanTopic("connected").publish()
        self.calibrated = table.getBooleanTopic("calibrated").publish()
        self.heartbeat = table.getIntegerTopic("heartbeat").publish()
        self.fps = table.getDoubleTopic("fps").publish()
        self.latency = table.getDoubleTopic("latencyMs").publish(fast)
        self.has_target = table.getBooleanTopic("hasTarget").publish(fast)
        self.tag_ids = table.getIntegerArrayTopic("tagIds").publish(fast)
        self.targets = table.getDoubleArrayTopic("targets").publish(fast)
        self.botpose = table.getDoubleArrayTopic("botpose").publish(fast)
        self.robot_pose = inst.getStructTopic(f"{table.getPath()}/robotPose", Pose3d).publish(fast)
        # Self-describing labels. Publishers must stay referenced or the topics vanish.
        self.target_fields = table.getStringArrayTopic("targetFields").publish()
        self.target_fields.set(TARGET_FIELDS)
        self.botpose_fields = table.getStringArrayTopic("botposeFields").publish()
        self.botpose_fields.set(BOTPOSE_FIELDS)


class NtPublisher:
    def __init__(self):
        self.inst = ntcore.NetworkTableInstance.getDefault()
        self._lock = threading.Lock()
        self._cams: dict[str, CameraTopics] = {}
        self._root = "MiniPCVision"
        self._status_hb = None
        self._status_cams = None
        self._hb = 0
        self._on_configure: list = []  # called with (inst, root table) after each (re)connect

    def on_configure(self, fn) -> None:
        self._on_configure.append(fn)

    @property
    def root(self) -> str:
        return self._root

    def configure(self, nt_cfg: dict, camera_names: list[str]) -> None:
        with self._lock:
            self.inst.stopClient()
            self._cams.clear()
            self._root = nt_cfg["rootTable"].strip("/") or "MiniPCVision"
            self.inst.startClient4(nt_cfg["clientName"])
            port = int(nt_cfg["port"])
            if nt_cfg["mode"] == "team":
                self.inst.setServerTeam(int(nt_cfg["team"]), port)
                where = f"team {nt_cfg['team']}"
            else:
                self.inst.setServer(nt_cfg["address"], port)
                where = nt_cfg["address"]
            log.info("NetworkTables client -> %s:%d, table /%s", where, port, self._root)
            status = self.inst.getTable(self._root).getSubTable("status")
            self._status_hb = status.getIntegerTopic("heartbeat").publish()
            self._status_cams = status.getStringArrayTopic("cameras").publish()
            self._status_cams.set(camera_names)
            for name in camera_names:
                self._cams[name] = CameraTopics(self.inst.getTable(self._root).getSubTable(name), self.inst)
            for fn in self._on_configure:
                fn(self.inst, self.inst.getTable(self._root))

    def connected(self) -> bool:
        return self.inst.isConnected()

    def connection_info(self) -> list[dict]:
        return [{"remote": c.remote_ip, "port": c.remote_port, "protocol": c.protocol_version}
                for c in self.inst.getConnections()]

    def tick(self) -> None:
        with self._lock:
            if self._status_hb:
                self._hb += 1
                self._status_hb.set(self._hb)

    def camera_status(self, name: str, connected: bool, calibrated: bool, fps: float) -> None:
        with self._lock:
            t = self._cams.get(name)
            if t:
                t.connected.set(connected)
                t.calibrated.set(calibrated)
                t.fps.set(fps)

    def publish(self, name: str, seq: int, result: FrameResult, latency_ms: float) -> None:
        with self._lock:
            t = self._cams.get(name)
            if t is None:
                return
            targets: list[float] = []
            for tag in result.tags:
                c = tag.camera_to_tag
                targets += [tag.id, tag.yaw, tag.pitch, tag.area, tag.ambiguity, tag.decision_margin,
                            c.X() if c else 0.0, c.Y() if c else 0.0, c.Z() if c else 0.0, tag.distance]
            t.heartbeat.set(seq)
            t.latency.set(latency_ms)
            t.has_target.set(bool(result.tags))
            t.tag_ids.set([tag.id for tag in result.tags])
            t.targets.set(targets)
            p = result.pose
            if p:
                t.botpose.set(pose_to_list(p.robot_pose) + [
                    len(p.tag_ids), p.avg_distance, p.ambiguity, latency_ms,
                    1.0 if p.multi_tag else 0.0, p.reprojection_error])
                t.robot_pose.set(p.robot_pose)
            else:
                t.botpose.set([])
        self.inst.flush()  # send now instead of waiting for the 100 ms NT batch
