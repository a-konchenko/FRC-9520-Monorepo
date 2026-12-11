"""Depth image -> 3D points, mount transforms and floor-plane calibration."""

from __future__ import annotations

import math

import cv2
import numpy as np


def rotation_matrix(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """Same rotation as WPILib Rotation3d(roll, pitch, yaw): R = Rz(yaw) Ry(pitch) Rx(roll)."""
    r, p, y = (math.radians(float(a)) for a in (roll_deg, pitch_deg, yaw_deg))
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def mount_transform(mount: dict) -> tuple[np.ndarray, np.ndarray]:
    return (rotation_matrix(mount["roll"], mount["pitch"], mount["yaw"]),
            np.array([mount["x"], mount["y"], mount["z"]], dtype=np.float64))


def depth_points(depth: np.ndarray, K: np.ndarray, stride: int, mask: np.ndarray | None = None,
                 min_depth: float = 0.05, max_depth: float = 20.0):
    """Sampled depth pixels -> (points in WPILib camera frame Nx3, pixel u, pixel v).

    Assumes the depth image is rectified/undistorted (true for ZED, Orbbec and
    RealSense aligned depth)."""
    d = depth[::stride, ::stride]
    v, u = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
    ok = np.isfinite(d) & (d > min_depth) & (d < max_depth)
    if mask is not None:
        ok &= ~mask[::stride, ::stride]
    z, u, v = d[ok].astype(np.float64), u[ok], v[ok]
    x = (u - K[0, 2]) / K[0, 0] * z  # optical right
    y = (v - K[1, 2]) / K[1, 1] * z  # optical down
    return np.stack([z, -x, -y], axis=1), u, v


def to_robot(points_cam: np.ndarray, mount: dict) -> np.ndarray:
    R, t = mount_transform(mount)
    return points_cam @ R.T + t


def pixel_to_camera(u: float, v: float, z: float, K: np.ndarray) -> np.ndarray:
    x = (u - K[0, 2]) / K[0, 0] * z
    y = (v - K[1, 2]) / K[1, 1] * z
    return np.array([z, -x, -y])


def fit_floor(points_cam: np.ndarray, iterations: int = 300, threshold: float = 0.02,
              seed: int = 0) -> dict:
    """RANSAC plane fit; returns the camera height, pitch and roll implied by the floor.

    Floor normal n (pointing up, toward the camera) in camera frame relates to
    the mount as n = (-sin p, sin r cos p, cos r cos p), and the camera height
    is the camera origin's distance to the plane. Yaw, x and y can't be seen
    from a floor, so those stay as measured."""
    n_pts = len(points_cam)
    if n_pts < 200:
        raise ValueError("not enough depth points; point the camera at more floor")
    rng = np.random.default_rng(seed)
    best_inliers, best = 0, None
    for _ in range(iterations):
        a, b, c = points_cam[rng.choice(n_pts, 3, replace=False)]
        n = np.cross(b - a, c - a)
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm
        d = -n @ a
        if d < 0:
            n, d = -n, -d  # orient so the camera origin is on the positive side
        if n[2] < 0.5:  # floor must be roughly "up" for a camera that is not upside down
            continue
        inl = np.abs(points_cam @ n + d) < threshold
        cnt = int(inl.sum())
        if cnt > best_inliers:
            best_inliers, best = cnt, inl
    if best is None:
        raise ValueError("no floor plane found; is the camera looking at the floor?")
    # Least-squares refine on the inliers.
    p = points_cam[best]
    centroid = p.mean(axis=0)
    _, _, vt = np.linalg.svd(p - centroid)
    n = vt[2]
    d = -n @ centroid
    if d < 0:
        n, d = -n, -d
    resid = np.abs(p @ n + d)
    pitch = -math.degrees(math.asin(max(-1.0, min(1.0, n[0]))))
    roll = math.degrees(math.atan2(n[1], n[2]))
    return {"z": float(d), "pitch": float(pitch), "roll": float(roll),
            "inlierFraction": round(best_inliers / n_pts, 3), "rmsError": float(np.sqrt(np.mean(resid ** 2))),
            "points": int(n_pts)}


def colorize_depth(depth: np.ndarray, max_depth: float) -> np.ndarray:
    d = np.clip(np.nan_to_num(depth) / max(0.1, max_depth), 0, 1)
    img = cv2.applyColorMap((255 - d * 255).astype(np.uint8), cv2.COLORMAP_JET)
    img[(depth <= 0) | ~np.isfinite(depth)] = 0
    return img
