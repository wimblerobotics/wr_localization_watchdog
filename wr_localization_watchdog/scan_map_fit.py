# Copyright 2026 Wimble Robotics
# SPDX-License-Identifier: Apache-2.0
"""Score a 2D laser scan against an occupancy map at candidate poses.

AMCL's likelihood field rewards a beam that ends anywhere inside an occupied
cell, so a solid block in the map (a closet, a water heater, a counter drawn
filled) attracts the particle cloud: on 2026-10-23 AMCL slid 0.25 m into such
a block after a threshold bump and still scored as well as the true pose.
This module measures distance to occupied *edges* instead (cells that touch
free space), so beams that land deep inside a solid region count as misses.

``local_fit`` compares the fit at a given pose with the best fit in a small
window around it. A correctly localized robot is near the local optimum even
in cluttered rooms where the absolute fit is modest; a displaced pose is not.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence

import numpy as np


# NumPy only: the ROS entry points run on the system interpreter, where
# SciPy is not installed (on 2026-10-23 a SciPy import killed the watchdog at
# startup for a whole patrol).
def _eroded(mask: np.ndarray) -> np.ndarray:
    """4-connected binary erosion; cells outside the grid are free."""
    padded = np.pad(mask, 1, constant_values=False)
    return (padded[1:-1, 1:-1] & padded[:-2, 1:-1] & padded[2:, 1:-1]
            & padded[1:-1, :-2] & padded[1:-1, 2:])


def _shift(values: np.ndarray, offset: int, axis: int,
           fill) -> np.ndarray:
    """out[i] = values[i + offset] along ``axis``, ``fill`` outside."""
    out = np.full_like(values, fill)
    size = values.shape[axis]
    if abs(offset) >= size:
        return out
    src = [slice(None)] * values.ndim
    dst = [slice(None)] * values.ndim
    if offset >= 0:
        src[axis] = slice(offset, size)
        dst[axis] = slice(0, size - offset)
    else:
        src[axis] = slice(0, size + offset)
        dst[axis] = slice(-offset, size)
    out[tuple(dst)] = values[tuple(src)]
    return out


def _edge_distance(edges: np.ndarray, radius: int) -> np.ndarray:
    """Euclidean distance in cells to the nearest edge, exact up to radius.

    Separable: nearest edge along each row, then the minimum over nearby rows
    of (row distance)^2 + (column distance)^2.
    """
    row_distance = np.full(edges.shape, np.inf)
    for offset in range(radius + 1):
        for signed in {offset, -offset}:
            hit = _shift(edges, signed, axis=1, fill=False)
            row_distance[hit] = np.minimum(row_distance[hit], offset)
    squared = row_distance * row_distance
    best = squared.copy()
    for offset in range(1, radius + 1):
        for signed in (offset, -offset):
            candidate = _shift(squared, signed, axis=0, fill=np.inf)
            np.minimum(best, candidate + offset * offset, out=best)
    return np.sqrt(best)


@dataclass(frozen=True)
class EdgeMap:
    """Distance (m) from each cell to the nearest occupied edge cell.

    Distances beyond ``max_distance`` (default 0.5 m) are ``inf``; fits only
    ask whether a beam lands within ~0.10 m of an edge.
    """

    distance: np.ndarray
    resolution: float
    origin_x: float
    origin_y: float

    @classmethod
    def from_occupancy(cls, data: Sequence[int], width: int, height: int,
                       resolution: float, origin_x: float,
                       origin_y: float, occupied_threshold: int = 65,
                       max_distance: float = 0.5) -> 'EdgeMap':
        """Build from nav_msgs/OccupancyGrid data (row 0 = lowest y)."""
        grid = np.asarray(data, dtype=np.int16).reshape(height, width)
        occupied = grid >= occupied_threshold
        edges = occupied & ~_eroded(occupied)
        distance = _edge_distance(edges, int(math.ceil(max_distance / resolution)))
        distance = distance * resolution
        distance[distance > max_distance] = np.inf
        return cls(distance.astype(np.float32), resolution,
                   origin_x, origin_y)

    def lookup(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Edge distance (m) at map points; inf outside the map or far from edges."""
        cols = np.floor((x - self.origin_x) / self.resolution).astype(int)
        rows = np.floor((y - self.origin_y) / self.resolution).astype(int)
        height, width = self.distance.shape
        inside = (cols >= 0) & (cols < width) & (rows >= 0) & (rows < height)
        result = np.full(x.shape, np.inf, dtype=np.float32)
        result[inside] = self.distance[rows[inside], cols[inside]]
        return result


@dataclass(frozen=True)
class FitResult:
    """How well a scan fits the map at a pose and at the best pose nearby."""

    fraction: float          # beams within the hit tolerance at the pose
    best_fraction: float     # best fraction within the search window
    best_dx: float           # map-frame offset of the best pose (m)
    best_dy: float
    best_dyaw: float         # rad
    beams: int

    @property
    def best_offset_m(self) -> float:
        """Distance (m) from the pose to the best-fitting pose nearby."""
        return math.hypot(self.best_dx, self.best_dy)

    @property
    def deficit(self) -> float:
        """How much better the best nearby pose fits than the pose."""
        return self.best_fraction - self.fraction


def scan_points(ranges: Sequence[float], angle_min: float,
                angle_increment: float, sensor_x: float, sensor_y: float,
                sensor_yaw: float, min_range: float = 0.25,
                max_range: float = 8.0, max_beams: int = 180
                ) -> np.ndarray:
    """Return (N, 2) beam end points in the robot base frame."""
    values = np.asarray(ranges, dtype=np.float64)
    angles = angle_min + np.arange(values.size) * angle_increment
    valid = np.isfinite(values) & (values >= min_range) & (values <= max_range)
    values = values[valid]
    angles = angles[valid]
    if values.size > max_beams > 0:
        keep = np.linspace(0, values.size - 1, max_beams).astype(int)
        values = values[keep]
        angles = angles[keep]
    cos_s = math.cos(sensor_yaw)
    sin_s = math.sin(sensor_yaw)
    lx = values * np.cos(angles)
    ly = values * np.sin(angles)
    return np.column_stack((sensor_x + cos_s * lx - sin_s * ly,
                            sensor_y + sin_s * lx + cos_s * ly))


def fit_fraction(edge_map: EdgeMap, points: np.ndarray, x: float, y: float,
                 yaw: float, tolerance: float = 0.10) -> float:
    """Fraction of beam end points within `tolerance` of an occupied edge."""
    if points.size == 0:
        return 0.0
    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)
    wx = x + cos_y * points[:, 0] - sin_y * points[:, 1]
    wy = y + sin_y * points[:, 0] + cos_y * points[:, 1]
    return float(np.mean(edge_map.lookup(wx, wy) <= tolerance))


def local_fit(edge_map: EdgeMap, points: np.ndarray, x: float, y: float,
              yaw: float, tolerance: float = 0.10,
              window_m: float = 0.30, step_m: float = 0.05,
              window_rad: float = math.radians(9.0),
              step_rad: float = math.radians(3.0)) -> Optional[FitResult]:
    """Score the pose and the best pose in a window around it."""
    if points.shape[0] < 20:
        return None
    here = fit_fraction(edge_map, points, x, y, yaw, tolerance)
    offsets = np.arange(-window_m, window_m + 1e-9, step_m)
    yaw_offsets = np.arange(-window_rad, window_rad + 1e-9, step_rad)
    best = (here, 0.0, 0.0, 0.0)
    for dyaw in yaw_offsets:
        cos_y = math.cos(yaw + dyaw)
        sin_y = math.sin(yaw + dyaw)
        bx = cos_y * points[:, 0] - sin_y * points[:, 1]
        by = sin_y * points[:, 0] + cos_y * points[:, 1]
        for dx in offsets:
            wx = x + dx + bx
            for dy in offsets:
                score = float(np.mean(
                    edge_map.lookup(wx, y + dy + by) <= tolerance))
                if score > best[0] + 1e-9:
                    best = (score, float(dx), float(dy), float(dyaw))
    return FitResult(here, best[0], best[1], best[2], best[3],
                     int(points.shape[0]))


def pose_is_displaced(result: FitResult, min_deficit: float = 0.15,
                      min_offset_m: float = 0.15) -> bool:
    """True when a clearly better fit exists at a translated pose.

    Yaw-only improvements are ignored: scan/pose timestamp skew during turns
    routinely produces 6-9 degree "better" fits on correct poses, and large
    heading errors are caught by the gyro check instead. On the 2026-10-23
    bag these thresholds flagged every displaced pose and none of 150+
    correct ones.
    """
    return (result.deficit >= min_deficit
            and result.best_offset_m >= min_offset_m)
