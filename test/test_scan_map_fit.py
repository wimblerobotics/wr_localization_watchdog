# Copyright 2026 Wimble Robotics
# SPDX-License-Identifier: Apache-2.0
"""Tests for the edge-distance scan-to-map fit."""

import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from wr_localization_watchdog.scan_map_fit import (  # noqa: E402
    EdgeMap,
    local_fit,
    pose_is_displaced,
    scan_points,
)

RESOLUTION = 0.025


def _room():
    """5 x 4 m room with a solid 0.6 x 0.6 m block (a water heater)."""
    width, height = 200, 160
    grid = np.zeros((height, width), dtype=np.int16)
    grid[:2, :] = grid[-2:, :] = 100
    grid[:, :2] = grid[:, -2:] = 100
    grid[40:64, 120:144] = 100
    return grid


def _raycast(grid, x, y, yaw, count=360, max_range=8.0):
    angles = -math.pi + np.arange(count) * (2 * math.pi / count)
    ranges = []
    for angle in angles:
        r = 0.05
        while r < max_range:
            px = x + r * math.cos(yaw + angle)
            py = y + r * math.sin(yaw + angle)
            row, col = int(py / RESOLUTION), int(px / RESOLUTION)
            if grid[row, col] >= 65:
                break
            r += RESOLUTION / 2
        ranges.append(r)
    return ranges, -math.pi, 2 * math.pi / count


@pytest.fixture(scope='module')
def scene():
    grid = _room()
    edge_map = EdgeMap.from_occupancy(
        grid.ravel(), grid.shape[1], grid.shape[0], RESOLUTION, 0.0, 0.0)
    ranges, angle_min, increment = _raycast(grid, 2.6, 1.3, 0.3)
    points = scan_points(ranges, angle_min, increment, 0.0, 0.0, 0.0)
    return edge_map, points


def test_block_interior_is_far_from_edges(scene):
    edge_map, _ = scene
    centre = edge_map.lookup(np.array([3.3]), np.array([1.3]))
    assert centre[0] > 0.2


def test_true_pose_fits_and_is_not_displaced(scene):
    edge_map, points = scene
    result = local_fit(edge_map, points, 2.6, 1.3, 0.3)
    assert result.fraction > 0.9
    assert not pose_is_displaced(result)


def test_pose_shifted_toward_block_is_displaced(scene):
    edge_map, points = scene
    result = local_fit(edge_map, points, 2.85, 1.3, 0.3)
    assert pose_is_displaced(result)
    assert result.best_dx == pytest.approx(-0.25, abs=0.06)


def test_sparse_scan_returns_none(scene):
    edge_map, points = scene
    assert local_fit(edge_map, points[:5], 2.6, 1.3, 0.3) is None


def test_scan_points_apply_mount_pose():
    points = scan_points([1.0], 0.0, 0.1, 0.18, 0.0, -math.pi / 2,
                         min_range=0.1)
    assert points[0] == pytest.approx([0.18, -1.0])


def test_edge_distance_matches_brute_force():
    rng = np.random.default_rng(3)
    occupied = rng.random((40, 50)) < 0.08
    occupied[10:20, 15:30] = True
    data = np.where(occupied, 100, 0).ravel()
    edge_map = EdgeMap.from_occupancy(data, 50, 40, 0.05, 0.0, 0.0,
                                      max_distance=0.6)
    padded = np.pad(occupied, 1)
    interior = (padded[1:-1, 1:-1] & padded[:-2, 1:-1] & padded[2:, 1:-1]
                & padded[1:-1, :-2] & padded[1:-1, 2:])
    rows, cols = np.nonzero(occupied & ~interior)
    assert not (occupied & ~interior)[15, 20]
    grid_r, grid_c = np.mgrid[0:40, 0:50]
    exact = np.sqrt(np.min((grid_r[..., None] - rows) ** 2
                           + (grid_c[..., None] - cols) ** 2, axis=-1)) * 0.05
    within = exact <= 0.6
    np.testing.assert_allclose(edge_map.distance[within], exact[within], atol=1e-6)
    assert np.isinf(edge_map.distance[~within]).all()
