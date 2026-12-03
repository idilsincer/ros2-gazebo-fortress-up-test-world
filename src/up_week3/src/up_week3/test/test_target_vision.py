"""Tests for target colour verification (skipped when OpenCV is absent)."""

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

cv2 = pytest.importorskip('cv2')

from up_week3.target_vision import bbox_to_range, red_pixel_stats  # noqa: E402


def make_image(bgr):
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    image[120:360, 220:420] = bgr
    return image


def test_true_red_is_verified():
    image = make_image((0, 0, 255))
    pure, like, ratio = red_pixel_stats(image, (220, 120, 200, 240))
    assert pure == 200 * 240
    assert like == pure
    assert ratio == pytest.approx(1.0)


def test_near_red_distractor_is_rejected():
    # Similar to the world's distractor panel (rgb 0.78, 0.20, 0.06).
    image = make_image((15, 51, 199))
    pure, like, ratio = red_pixel_stats(image, (220, 120, 200, 240))
    assert like > 0
    assert pure == 0
    assert ratio == 0.0


def test_bbox_range_is_inverse_to_apparent_width():
    near = bbox_to_range((0, 0, 400, 400), 640, 1.2217, 1.2)
    far = bbox_to_range((0, 0, 100, 100), 640, 1.2217, 1.2)
    assert near < far
    # 320 px wide ~ 1.7 m for a 1.2 m panel with the 70 deg camera.
    assert 1.5 < bbox_to_range((0, 0, 320, 320), 640, 1.2217, 1.2) < 1.8


def test_panel_fit_recovers_centre_when_one_edge_is_clipped():
    from math import tan
    from types import SimpleNamespace

    from up_week3.target_vision import panel_from_scan

    fov = 1.2217
    focal = 320 / tan(fov / 2)
    # Panel centre is 0.28 m to camera-left. Its left edge is off-screen.
    distance, lateral = 1.0, 0.28
    angles = np.linspace(-np.pi, np.pi, 721)
    cosines = np.cos(angles)
    ranges = np.full_like(angles, np.inf)
    facing = cosines > 0.01
    intersections = (distance + 0.438) * np.tan(angles)
    visible = facing & (abs(intersections - lateral) <= 0.6)
    ranges[visible] = (distance + 0.438) / cosines[visible]
    scan = SimpleNamespace(ranges=ranges, range_min=0.16, range_max=15.0,
                           angle_min=angles[0], angle_increment=angles[1] - angles[0])
    right = 320 - focal * (lateral - 0.6) / distance
    offset, measured_distance = panel_from_scan((0, 0, right + 1, 480), 640, fov, 1.2, scan)
    assert measured_distance == pytest.approx(distance, abs=0.01)
    assert offset == pytest.approx(-lateral * focal / 320, abs=0.01)
