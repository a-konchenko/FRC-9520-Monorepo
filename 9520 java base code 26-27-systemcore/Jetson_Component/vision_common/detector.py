"""AprilTag detection and robot pose estimation."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np
import robotpy_apriltag as apriltag
from wpimath.geometry import Pose3d, Transform3d, Translation3d

from .geometry import (CV_FROM_WPI, camera_pose_from_pnp, pose_to_list, rotation_from_matrix,
                       tag_corners_field)


def load_field_layout(field_cfg: dict) -> apriltag.AprilTagFieldLayout:
    if field_cfg["layout"] == "custom":
        return apriltag.AprilTagFieldLayout(field_cfg["customLayoutPath"])
    return apriltag.AprilTagFieldLayout.loadField(getattr(apriltag.AprilTagField, field_cfg["layout"]))


def field_layout_names() -> list[str]:
    return [n for n in dir(apriltag.AprilTagField) if n.startswith("k") and n != "kNumFields"]


@dataclass
class Intrinsics:
    camera_matrix: np.ndarray
    dist: np.ndarray
    calibrated: bool

    @staticmethod
    def from_config(cam_cfg: dict, width: int, height: int) -> "Intrinsics":
        i = cam_cfg["intrinsics"]
        if float(i.get("fx") or 0) > 0:
            k = np.array([[i["fx"], 0, i["cx"]], [0, i["fy"], i["cy"]], [0, 0, 1]], dtype=np.float64)
            cw, ch = int(i.get("width") or width), int(i.get("height") or height)
            if (cw, ch) != (width, height) and cw > 0 and ch > 0:
                # Calibrated at another resolution: scale (only right for the same aspect/crop).
                k[0, :] *= width / cw
                k[1, :] *= height / ch
            dist = np.array(i.get("dist") or [0, 0, 0, 0, 0], dtype=np.float64)
            return Intrinsics(k, dist, True)
        f = (width / 2.0) / math.tan(math.radians(float(cam_cfg["fallbackFovDeg"])) / 2.0)
        k = np.array([[f, 0, width / 2.0], [0, f, height / 2.0], [0, 0, 1]], dtype=np.float64)
        return Intrinsics(k, np.zeros(5), False)


@dataclass
class TagObservation:
    id: int
    corners: np.ndarray  # 4x2 pixels, detector order
    decision_margin: float
    hamming: int
    yaw: float = 0.0  # degrees, + = tag is to the LEFT of center (WPILib CCW+)
    pitch: float = 0.0  # degrees, + = tag is ABOVE center
    area: float = 0.0  # percent of image
    ambiguity: float = -1.0
    camera_to_tag: Transform3d | None = None
    distance: float = 0.0


@dataclass
class PoseResult:
    robot_pose: Pose3d
    camera_pose: Pose3d
    tag_ids: list[int]
    ambiguity: float
    reprojection_error: float
    avg_distance: float
    multi_tag: bool


@dataclass
class FrameResult:
    tags: list[TagObservation] = field(default_factory=list)
    pose: PoseResult | None = None
    rejected_reason: str = ""


class TagPipeline:
    """Detector + pose solver for one camera. Rebuilt whenever settings change."""

    def __init__(self, cfg: dict, cam_cfg: dict, layout: apriltag.AprilTagFieldLayout,
                 robot_to_camera: Transform3d):
        d = cfg["detector"]
        self.det = apriltag.AprilTagDetector()
        if not self.det.addFamily(d["family"], int(d["maxHamming"])):
            raise ValueError(f"unknown tag family {d['family']}")
        c = apriltag.AprilTagDetector.Config()
        c.numThreads = int(d["numThreads"])
        c.quadDecimate = float(d["quadDecimate"])
        c.quadSigma = float(d["quadSigma"])
        c.refineEdges = bool(d["refineEdges"])
        c.decodeSharpening = float(d["decodeSharpening"])
        self.det.setConfig(c)
        q = self.det.getQuadThresholdParameters()
        q.minClusterPixels = int(d["minClusterPixels"])
        q.criticalAngle = math.radians(float(d["criticalAngleDeg"]))
        q.maxLineFitMSE = float(d["maxLineFitMSE"])
        q.minWhiteBlackDiff = int(d["minWhiteBlackDiff"])
        self.det.setQuadThresholdParameters(q)

        self.max_hamming = int(d["maxHamming"])
        self.min_margin = float(d["minDecisionMargin"])
        self.allowed = set(d["allowedTagIds"])
        self.pose_cfg = cfg["pose"]
        self.tag_size = float(cfg["field"]["tagSize"])
        self.layout = layout
        self.field_length = layout.getFieldLength()
        self.field_width = layout.getFieldWidth()
        self.tag_corners = {t.ID: tag_corners_field(t.pose, self.tag_size) for t in layout.getTags()}
        self.robot_to_camera = robot_to_camera
        self.camera_to_robot = robot_to_camera.inverse()
        self.cam_cfg = cam_cfg
        self._intr: Intrinsics | None = None
        self._intr_size = (0, 0)

    def intrinsics(self, width: int, height: int) -> Intrinsics:
        if self._intr is None or self._intr_size != (width, height):
            self._intr = Intrinsics.from_config(self.cam_cfg, width, height)
            self._intr_size = (width, height)
        return self._intr

    def process(self, gray: np.ndarray) -> FrameResult:
        h, w = gray.shape[:2]
        intr = self.intrinsics(w, h)
        out = FrameResult()
        for det in self.det.detect(gray):
            tid = det.getId()
            if det.getHamming() > self.max_hamming or det.getDecisionMargin() < self.min_margin:
                continue
            if self.allowed and tid not in self.allowed:
                continue
            corners = np.array([[det.getCorner(i).x, det.getCorner(i).y] for i in range(4)])
            obs = TagObservation(tid, corners, det.getDecisionMargin(), det.getHamming())
            self._angles(obs, intr, w, h)
            self._single_tag(obs, intr)
            out.tags.append(obs)
        out.pose, out.rejected_reason = self._robot_pose(out.tags, intr)
        return out

    @staticmethod
    def _angles(obs: TagObservation, intr: Intrinsics, w: int, h: int) -> None:
        center = obs.corners.mean(axis=0).reshape(1, 1, 2)
        u = cv2.undistortPoints(center, intr.camera_matrix, intr.dist).reshape(2)
        obs.yaw = -math.degrees(math.atan(u[0]))
        obs.pitch = -math.degrees(math.atan(u[1]))
        obs.area = 100.0 * abs(cv2.contourArea(obs.corners.astype(np.float32))) / float(w * h)

    def _single_tag(self, obs: TagObservation, intr: Intrinsics) -> None:
        """Camera-relative pose of one tag (works for tags that are not in the layout too)."""
        hs = self.tag_size / 2
        # Tag-local frame, OpenCV IPPE_SQUARE order: TL, TR, BR, BL with +y up.
        obj = np.array([[-hs, hs, 0], [hs, hs, 0], [hs, -hs, 0], [-hs, -hs, 0]], dtype=np.float64)
        img = obs.corners[[3, 2, 1, 0]].astype(np.float64)  # detector BL,BR,TR,TL -> TL,TR,BR,BL
        try:
            n, rvecs, tvecs, errs = cv2.solvePnPGeneric(obj, img, intr.camera_matrix, intr.dist,
                                                        flags=cv2.SOLVEPNP_IPPE_SQUARE)
        except cv2.error:
            return
        if n == 0:
            return
        errs = np.asarray(errs).reshape(-1)
        obs.ambiguity = float(errs[0] / errs[1]) if n > 1 and errs[1] > 0 else 0.0
        t = tvecs[0].reshape(3)
        obs.distance = float(np.linalg.norm(t))
        # IPPE tag frame: +x viewer's right, +y up, +z out of the face.
        # WPILib tag frame: +X out of the face, +Y viewer's right, +Z up.
        r_cv_from_ippe, _ = cv2.Rodrigues(rvecs[0])
        ippe_from_tag = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]], dtype=np.float64)
        r_cv_from_tag = r_cv_from_ippe @ ippe_from_tag
        r_cam_from_tag = CV_FROM_WPI.T @ r_cv_from_tag
        p = CV_FROM_WPI.T @ t
        obs.camera_to_tag = Transform3d(Translation3d(*map(float, p)), rotation_from_matrix(r_cam_from_tag))

    def _robot_pose(self, tags: list[TagObservation], intr: Intrinsics) -> tuple[PoseResult | None, str]:
        known = [t for t in tags if t.id in self.tag_corners]
        if not known:
            return None, "no field tags" if tags else ""
        pc = self.pose_cfg
        if len(known) >= 2 and pc["multiTag"]:
            obj = np.vstack([self.tag_corners[t.id] for t in known])
            img = np.vstack([t.corners for t in known]).astype(np.float64)
            ok, rvec, tvec = cv2.solvePnP(obj, img, intr.camera_matrix, intr.dist, flags=cv2.SOLVEPNP_SQPNP)
            if not ok:
                return None, "multi-tag solve failed"
            rvec, tvec = cv2.solvePnPRefineLM(obj, img, intr.camera_matrix, intr.dist, rvec, tvec)
            err = self._reproj(obj, img, rvec, tvec, intr)
            cam = camera_pose_from_pnp(rvec, tvec)
            result = self._finish(cam, known, 0.0, err, True)
            limit = float(pc["maxMultiTagDistance"])
        else:
            best = min(known, key=lambda t: t.ambiguity if t.ambiguity >= 0 else 9)
            if best.ambiguity > float(pc["maxAmbiguity"]):
                return None, f"ambiguity {best.ambiguity:.2f}"
            obj = self.tag_corners[best.id]
            img = best.corners.astype(np.float64)
            n, rvecs, tvecs, errs = cv2.solvePnPGeneric(obj, img, intr.camera_matrix, intr.dist,
                                                        flags=cv2.SOLVEPNP_IPPE)
            if n == 0:
                return None, "single-tag solve failed"
            cam = camera_pose_from_pnp(rvecs[0], tvecs[0])
            err = float(np.asarray(errs).reshape(-1)[0])
            result = self._finish(cam, [best], best.ambiguity, err, False)
            limit = float(pc["maxSingleTagDistance"])
        if result.avg_distance > limit:
            return None, f"too far ({result.avg_distance:.1f} m)"
        rp = result.robot_pose
        m = float(pc["fieldMargin"])
        if not (-m <= rp.X() <= self.field_length + m and -m <= rp.Y() <= self.field_width + m):
            return None, "pose off field"
        if abs(rp.Z()) > float(pc["maxHeightError"]):
            return None, f"pose height {rp.Z():.2f} m"
        return result, ""

    def _finish(self, cam: Pose3d, used: list[TagObservation], amb: float, err: float, multi: bool) -> PoseResult:
        robot = cam.transformBy(self.camera_to_robot)
        dists = []
        for t in used:
            tp = self.layout.getTagPose(t.id)
            if tp is not None:
                dists.append(cam.translation().distance(tp.translation()))
        return PoseResult(robot, cam, [t.id for t in used], amb, err,
                          float(np.mean(dists)) if dists else 0.0, multi)

    @staticmethod
    def _reproj(obj, img, rvec, tvec, intr: Intrinsics) -> float:
        proj, _ = cv2.projectPoints(obj, rvec, tvec, intr.camera_matrix, intr.dist)
        return float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))


def result_to_json(r: FrameResult) -> dict:
    tags = [{
        "id": t.id, "yaw": round(t.yaw, 2), "pitch": round(t.pitch, 2), "area": round(t.area, 3),
        "ambiguity": round(t.ambiguity, 3), "margin": round(t.decision_margin, 1),
        "distance": round(t.distance, 3),
    } for t in r.tags]
    pose = None
    if r.pose:
        pose = {"robot": [round(v, 4) for v in pose_to_list(r.pose.robot_pose)],
                "tagIds": r.pose.tag_ids, "multiTag": r.pose.multi_tag,
                "ambiguity": round(r.pose.ambiguity, 3),
                "reprojError": round(r.pose.reprojection_error, 3),
                "avgDistance": round(r.pose.avg_distance, 3)}
    return {"tags": tags, "pose": pose, "rejected": r.rejected_reason}
