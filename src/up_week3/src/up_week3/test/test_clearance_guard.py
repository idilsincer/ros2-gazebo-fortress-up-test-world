import numpy as np
import pytest

pytest.importorskip('rclpy')

from up_week3.maze_explorer import MazeExplorer


def explorer_with_points(points):
    explorer = object.__new__(MazeExplorer)
    explorer.nearby_points = np.array(points)
    parameters = {'safety_distance': 0.10, 'max_linear_speed': 0.60,
                  'max_lateral_speed': 0.25}
    explorer._param = parameters.__getitem__
    return explorer


def test_clearance_guard_brakes_before_front_wall():
    explorer = explorer_with_points([(0.52, y) for y in np.linspace(-0.3, 0.3, 9)])
    forward, lateral, turn = explorer.clearance_limited_command(0.6, 0.0, 0.0)
    assert forward <= 0.0
    assert abs(lateral) <= 0.25
    assert turn == 0.0


def test_clearance_guard_preserves_command_in_open_space():
    explorer = explorer_with_points([(1.35, 0.10), (1.30, -0.20), (0.0, 1.45)])
    assert explorer.clearance_limited_command(0.45, 0.0, 0.60) == (0.45, 0.0, 0.60)
