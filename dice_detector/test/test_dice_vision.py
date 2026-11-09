"""Offline tests for the vision core using synthetic die images (no ROS needed)."""

import math

import cv2
import numpy as np
import pytest

from dice_detector.dice_vision import VisionParams, detect_die

# Pip positions in face coordinates [-1, 1]
_L, _C, _H = -0.5, 0.0, 0.5
PIP_LAYOUT = {
    1: [(_C, _C)],
    2: [(_L, _L), (_H, _H)],
    3: [(_L, _L), (_C, _C), (_H, _H)],
    4: [(_L, _L), (_H, _L), (_L, _H), (_H, _H)],
    5: [(_L, _L), (_H, _L), (_C, _C), (_L, _H), (_H, _H)],
    6: [(_L, _L), (_L, _C), (_L, _H), (_H, _L), (_H, _C), (_H, _H)],
}


def render_die(value, center=(320, 240), side=80, angle_deg=0.0, noise=6, seed=0,
               side_face=False):
    rng = np.random.default_rng(seed)
    img = np.full((480, 640, 3), 15, np.uint8)  # black background
    a = math.radians(angle_deg)
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    c = np.array(center, float)

    def to_img(x, y):
        return c + R @ (np.array([x, y]) * side / 2.0)

    if side_face:  # a darker red visible side face below the top face (slight oblique view)
        quad = np.array([to_img(-1, 1), to_img(1, 1), to_img(1, 1.35), to_img(-1, 1.35)])
        cv2.fillConvexPoly(img, np.int32(quad), (20, 20, 150))
        cv2.circle(img, tuple(np.int32(to_img(0, 1.17))), int(side * 0.06), (210, 210, 210), -1)

    corners = np.array([to_img(-1, -1), to_img(1, -1), to_img(1, 1), to_img(-1, 1)])
    cv2.fillConvexPoly(img, np.int32(corners), (30, 30, 200))  # BGR red
    for (x, y) in PIP_LAYOUT[value]:
        cv2.circle(img, tuple(np.int32(to_img(x, y))), int(side * 0.09), (240, 240, 240), -1,
                   cv2.LINE_AA)
    img = img.astype(np.int16) + rng.normal(0, noise, img.shape).astype(np.int16)
    return np.clip(img, 0, 255).astype(np.uint8)


@pytest.mark.parametrize("value", range(1, 7))
@pytest.mark.parametrize("angle", [0, 17, 45, 72])
def test_values_and_rotations(value, angle):
    img = render_die(value, angle_deg=angle, seed=value * 100 + angle)
    det = detect_die(img, VisionParams())
    assert det is not None
    assert det.value == value
    assert det.confidence > 0.5
    assert abs(det.center_px[0] - 320) < 3 and abs(det.center_px[1] - 240) < 3
    # edge direction modulo 90 deg
    err = (math.degrees(det.angle_rad) - angle) % 90
    assert min(err, 90 - err) < 4


@pytest.mark.parametrize("side", [30, 60, 150])
def test_scales(side):
    det = detect_die(render_die(5, side=side, angle_deg=10), VisionParams())
    assert det is not None and det.value == 5


@pytest.mark.parametrize("value", range(1, 7))
def test_visible_side_face_is_ignored(value):
    det = detect_die(render_die(value, angle_deg=20, side_face=True), VisionParams())
    assert det is not None
    assert det.value == value
    # centre should still be the top face centre (pip centroid)
    assert abs(det.center_px[0] - 320) < 3 and abs(det.center_px[1] - 240) < 3


def test_no_die():
    img = np.full((480, 640, 3), 15, np.uint8)
    assert detect_die(img, VisionParams()) is None


def test_params_from_dict():
    p = VisionParams.from_dict({"pip_v_min": 200.0, "min_pip_circularity": 1, "unknown": 3})
    assert p.pip_v_min == 200 and isinstance(p.pip_v_min, int)
    assert p.min_pip_circularity == 1.0 and isinstance(p.min_pip_circularity, float)
