"""Unit tests for the ROS-free occupancy grid / A* planner."""

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from up_week3.planning import (LocalGrid, astar, line_of_sight,  # noqa: E402
                               smooth_path)


def synthetic_map():
    """14 x 14 m room with one internal wall and a doorway."""
    grid = LocalGrid(resolution=0.2, size=14.0, origin=(-7.0, -7.0))
    # Wall from y=-3 to y=3 at x=0, doorway at y in (0.4, 1.6).
    grid.data[:, :] = 0
    col = grid.world_to_cell(0.0, 0.0)[0]
    for row in range(grid.height):
        y = grid.cell_to_world(col, row)[1]
        if not 0.4 < y < 1.6:
            grid.data[row, col - 1:col + 2] = 100
    return grid


def test_grid_geometry_roundtrip():
    grid = LocalGrid(0.1, 20.0, (-10.0, -10.0))
    for x, y in ((0.0, 0.0), (-3.3, 7.1), (9.9, -9.9)):
        col, row = grid.world_to_cell(x, y)
        bx, by = grid.cell_to_world(col, row)
        assert abs(bx - x) <= 0.051
        assert abs(by - y) <= 0.051


def test_astar_goes_around_wall():
    grid = synthetic_map()
    free = grid.inflate(0.4)
    start = grid.world_to_cell(-2.0, 0.0)
    goal = grid.world_to_cell(2.0, 0.0)
    path = astar(free, start, goal)
    assert path is not None
    # The straight line crosses the wall, so the path must detour through the
    # doorway and be longer than the 20-cell direct line is wide.
    assert len(path) > 18
    assert max(abs(grid.cell_to_world(c, r)[1]) for c, r in path) > 0.5
    assert path[0] == start
    assert path[-1] == goal
    # Every step is 8-connected and on free cells.
    for (c0, r0), (c1, r1) in zip(path, path[1:]):
        assert max(abs(c1 - c0), abs(r1 - r0)) == 1
        assert free[r1, c1]


def test_astar_returns_none_when_sealed():
    free = np.ones((80, 80), dtype=bool)
    free[20:60, 40] = False
    start = (10, 10)
    goal = (60, 10)
    # There is a gap above and below the partial wall.
    assert astar(free, start, goal) is not None
    free[:, 40] = False
    assert astar(free, start, goal) is None
    free[:, 40] = True
    free[10, 10] = False
    assert astar(free, start, goal) is None


def test_scan_marks_walls_and_free_space():
    grid = LocalGrid(0.1, 20.0, (-10.0, -10.0))
    ranges = [3.0] * 360
    grid.update_scan(0.0, 0.0, 0.0, ranges, -math.pi, 2 * math.pi / 360,
                     0.1, 20.0)
    # A cell 1 m ahead is free, the cell at ~3 m ahead is occupied.
    assert grid.data[grid.world_to_cell(0.0, 0.0)[1],
                     grid.world_to_cell(1.0, 0.0)[0]] == 0
    row = grid.world_to_cell(3.0, 0.0)[1]
    col = grid.world_to_cell(3.0, 0.0)[0]
    window = grid.data[max(0, row - 3):row + 4, max(0, col - 3):col + 4]
    assert np.any(window == 100)


def test_smooth_path_keeps_endpoints():
    grid = synthetic_map()
    free = grid.inflate(0.3)
    start = grid.world_to_cell(-2.0, -2.0)
    goal = grid.world_to_cell(2.0, 2.0)
    path = astar(free, start, goal)
    smooth = smooth_path(free, path)
    assert smooth[0] == start and smooth[-1] == goal
    for a, b in zip(smooth, smooth[1:]):
        assert line_of_sight(free, a, b)
    assert len(smooth) <= len(path)
