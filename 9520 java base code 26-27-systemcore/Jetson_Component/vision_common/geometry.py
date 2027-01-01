"""Conversions between OpenCV camera math and WPILib geometry.

OpenCV camera frame: +X right, +Y down, +Z out of the lens.
WPILib frames (robot, field, camera): +X forward, +Y left, +Z up.
"""

from __future__ import annotations

import math

import numpy as np
from wpimath.geometry import Pose3d, Quaternion, Rotation3d, Transform3d, Translation3d

# p_cv = CV_FROM_WPI @ p_wpi
CV_FROM_WPI = np.array([[0.0, -1.0, 0.0],
                        [0.0, 0.0, -1.0],
                        [1.0, 0.0, 0.0]])


def rotation_from_matrix(m: np.ndarray) -> Rotation3d:
    """3x3 rotation matrix -> Rotation3d (via a quaternion, numerically safe)."""
    t = m[0, 0] + m[1, 1] + m[2, 2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        w, x, y, z = 0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w, x, y, z = (m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w, x, y, z = (m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w, x, y, z = (m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s
    return Rotation3d(Quaternion(w, x, y, z).normalize())


def camera_pose_from_pnp(rvec: np.ndarray, tvec: np.ndarray) -> Pose3d:
    """solvePnP result (object points in the field frame) -> camera pose on the field."""
    import cv2

    r_cv_from_field, _ = cv2.Rodrigues(rvec)
    r_field_from_cv = r_cv_from_field.T
    position = -r_field_from_cv @ tvec.reshape(3)
    r_field_from_cam = r_field_from_cv @ CV_FROM_WPI
    return Pose3d(Translation3d(*map(float, position)), rotation_from_matrix(r_field_from_cam))


def transform_from_dict(d: dict) -> Transform3d:
    return Transform3d(
        Translation3d(float(d["x"]), float(d["y"]), float(d["z"])),
        Rotation3d(math.radians(float(d["roll"])), math.radians(float(d["pitch"])),
                   math.radians(float(d["yaw"]))),
    )


def tag_corners_field(tag_pose: Pose3d, tag_size: float) -> np.ndarray:
    """Field-frame corners of a tag in the detector's order.

    The WPILib detector reports corners bottom-left, bottom-right, top-right,
    top-left as seen by the camera. A tag's +X points out of its face, so for a
    viewer looking at it "right" is the tag's +Y.
    """
    h = tag_size / 2.0
    pts = []
    for y, z in ((-h, -h), (h, -h), (h, h), (-h, h)):
        p = tag_pose.transformBy(Transform3d(Translation3d(0, y, z), Rotation3d())).translation()
        pts.append((p.X(), p.Y(), p.Z()))
    return np.array(pts, dtype=np.float64)


def pose_to_list(p: Pose3d) -> list[float]:
    r = p.rotation()
    return [p.X(), p.Y(), p.Z(), r.X(), r.Y(), r.Z()]
