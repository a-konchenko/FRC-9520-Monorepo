"""Obstacle map from depth points (robot frame), for avoidance during auto.

Output is robot-relative so the Jetson never needs the robot's pose. The robot
code turns the boxes into field coordinates and hands them to PathPlanner.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np


@dataclass
class Obstacle:
    min_x: float
    min_y: float
    max_x: float
    max_y: float
    height: float  # tallest point seen in the blob (m)
    distance: float  # nearest point to the robot center (m)


@dataclass
class ObstacleResult:
    obstacles: list[Obstacle] = field(default_factory=list)
    sectors: list[float] = field(default_factory=list)  # nearest distance per slice, right -> left
    sector_angles: list[float] = field(default_factory=list)  # slice center angles (deg, robot frame)
    nearest: float = math.inf
    grid: np.ndarray | None = None  # occupancy image for the debug view
    grid_origin: tuple[float, float] = (0.0, 0.0)  # robot (x, y) of grid cell [0, 0]
    points_used: int = 0


def compute(points_robot: np.ndarray, cfg: dict, cam_yaw_deg: float, hfov_deg: float) -> ObstacleResult:
    ob = cfg
    out = ObstacleResult()
    rng = float(ob["maxRange"])
    cell = float(ob["cellSize"])
    n = int(ob["sectors"])
    half = hfov_deg / 2
    width = hfov_deg / n
    out.sector_angles = [cam_yaw_deg - half + width * (i + 0.5) for i in range(n)]
    out.sectors = [rng] * n

    p = points_robot
    if len(p):
        hl, hw = float(ob["robotLength"]) / 2, float(ob["robotWidth"]) / 2
        keep = (p[:, 2] > float(ob["minHeight"])) & (p[:, 2] < float(ob["maxHeight"]))
        keep &= (np.abs(p[:, 0]) <= rng) & (np.abs(p[:, 1]) <= rng)
        keep &= ~((np.abs(p[:, 0]) <= hl) & (np.abs(p[:, 1]) <= hw))  # our own bumpers
        p = p[keep]
    out.points_used = int(len(p))

    size = int(math.ceil(2 * rng / cell))
    grid = np.zeros((size, size), np.uint16)  # [ix (x), iy (y)]
    out.grid_origin = (-rng, -rng)
    if len(p):
        ix = np.clip(((p[:, 0] + rng) / cell).astype(int), 0, size - 1)
        iy = np.clip(((p[:, 1] + rng) / cell).astype(int), 0, size - 1)
        np.add.at(grid, (ix, iy), 1)
    occ = (grid >= int(ob["minPointsPerCell"])).astype(np.uint8)
    out.grid = occ
    # Join cells of one object that the sparse samples split apart (labels only;
    # the reported boxes still come from real occupied cells).
    joined = cv2.morphologyEx(occ, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))

    if occ.any():
        # Height of the tallest point in each cell, for the report.
        hmap = np.zeros((size, size), np.float32)
        if len(p):
            np.maximum.at(hmap, (ix, iy), p[:, 2].astype(np.float32))
        count, labels, stats, _ = cv2.connectedComponentsWithStats(joined, connectivity=8)
        labels = np.where(occ > 0, labels, 0)
        cx_idx, cy_idx = np.nonzero(occ)
        cell_x = -rng + (cx_idx + 0.5) * cell
        cell_y = -rng + (cy_idx + 0.5) * cell
        cell_d = np.hypot(cell_x, cell_y)
        cell_lab = labels[cx_idx, cy_idx]
        for lab in range(1, count):
            # stats columns are (col=iy, row=ix, w, h, area) in image terms
            if stats[lab, cv2.CC_STAT_AREA] < int(ob["minBoxCells"]):
                continue
            sel = cell_lab == lab
            if not sel.any():
                continue
            xs, ys = cx_idx[sel], cy_idx[sel]
            out.obstacles.append(Obstacle(
                min_x=-rng + xs.min() * cell, max_x=-rng + (xs.max() + 1) * cell,
                min_y=-rng + ys.min() * cell, max_y=-rng + (ys.max() + 1) * cell,
                height=float(hmap[labels == lab].max()), distance=float(cell_d[sel].min())))
        # Sectors: nearest occupied cell per angular slice.
        ang = np.degrees(np.arctan2(cell_y, cell_x))
        rel = (ang - (cam_yaw_deg - half) + 540) % 360 - 180  # handle wrap-around
        idx = np.floor(rel / width).astype(int)
        for i in range(n):
            s = idx == i
            if s.any():
                out.sectors[i] = float(min(rng, cell_d[s].min()))
        out.obstacles.sort(key=lambda o: o.distance)
        out.nearest = out.obstacles[0].distance if out.obstacles else math.inf
    return out


def render_map(res: ObstacleResult, cfg: dict, pieces: list, px: int = 400) -> np.ndarray:
    """Top-down debug view: robot at center, forward = up."""
    rng = float(cfg["maxRange"])
    img = np.full((px, px, 3), 25, np.uint8)
    s = px / (2 * rng)

    def P(x, y):
        return int(px / 2 - y * s), int(px / 2 - x * s)

    for r in range(1, int(rng) + 1):
        cv2.circle(img, (px // 2, px // 2), int(r * s), (50, 50, 50), 1)
    if res.grid is not None:
        xs, ys = np.nonzero(res.grid)
        cell = float(cfg["cellSize"])
        for ix, iy in zip(xs, ys):
            x, y = -rng + ix * cell, -rng + iy * cell
            cv2.rectangle(img, P(x + cell, y + cell), P(x, y), (60, 60, 160), -1)
    for o in res.obstacles:
        cv2.rectangle(img, P(o.max_x, o.max_y), P(o.min_x, o.min_y), (0, 0, 255), 2)
    for ang, d in zip(res.sector_angles, res.sectors):
        a = math.radians(ang)
        cv2.line(img, P(0, 0), P(d * math.cos(a), d * math.sin(a)), (0, 160, 0) if d >= rng else (0, 200, 255), 1)
    hl, hw = float(cfg["robotLength"]) / 2, float(cfg["robotWidth"]) / 2
    cv2.rectangle(img, P(hl, hw), P(-hl, -hw), (255, 255, 255), 2)
    cv2.line(img, P(0, 0), P(hl, 0), (255, 255, 255), 2)
    for gp in pieces:
        cv2.circle(img, P(gp.x, gp.y), 6, (0, 165, 255), -1)
    return img
