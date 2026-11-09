import math
from types import SimpleNamespace as NS

import pytest

from dice_pick_place.logic import (grasp_yaw_candidates, in_box, rpy_to_quaternion,
                                   usable_detection, wrap_pi, zone_for_value)


def test_zones():
    assert [zone_for_value(v) for v in range(1, 7)] == ["odd", "even"] * 3
    with pytest.raises(ValueError):
        zone_for_value(0)


def test_rpy_identity_and_pitch():
    assert rpy_to_quaternion(0, 0, 0) == pytest.approx((0, 0, 0, 1))
    q = rpy_to_quaternion(0, math.pi / 2, 0)
    assert q == pytest.approx((0, math.sqrt(0.5), 0, math.sqrt(0.5)))
    # yaw is applied about the fixed base Z axis after the pitch (tf2 setRPY convention)
    x, y, z, w = rpy_to_quaternion(0, math.pi / 2, math.pi / 2)
    assert x * x + y * y + z * z + w * w == pytest.approx(1)
    assert (x, y, z, w) == pytest.approx((-0.5, 0.5, 0.5, 0.5))


def test_yaw_candidates():
    c = grasp_yaw_candidates(0.3)
    assert c[0] == pytest.approx(0.3)
    assert len(c) == 4
    for a in c:  # all equivalent modulo 90 deg
        assert (a - 0.3) % (math.pi / 2) == pytest.approx(0, abs=1e-9) or \
            (a - 0.3) % (math.pi / 2) == pytest.approx(math.pi / 2, abs=1e-9)
    assert abs(wrap_pi(c[1])) <= abs(wrap_pi(c[2])) + 1e-9


def test_in_box():
    assert in_box((0.2, 0, 0.01), (0.1, -0.3, -0.05), (0.5, 0.3, 0.15))
    assert not in_box((0.6, 0, 0.01), (0.1, -0.3, -0.05), (0.5, 0.3, 0.15))


def _msg(**kw):
    d = dict(detected=True, value=4, stable=True, depth_source=0, confidence=0.9,
             header=NS(frame_id="base_link"))
    d.update(kw)
    return NS(**d)


def test_usable_detection():
    assert usable_detection(_msg(), "base_link") == (True, "")
    assert not usable_detection(_msg(detected=False), "base_link")[0]
    assert not usable_detection(_msg(value=0), "base_link")[0]
    assert not usable_detection(_msg(stable=False), "base_link")[0]
    assert not usable_detection(_msg(depth_source=2), "base_link")[0]
    assert not usable_detection(_msg(header=NS(frame_id="")), "base_link")[0]
    assert not usable_detection(_msg(header=NS(frame_id="world")), "base_link")[0]
    assert not usable_detection(_msg(confidence=0.2), "base_link", 0.5)[0]


def test_load_params_file_fixes_ints(tmp_path):
    from dice_pick_place.logic import load_params_file
    p = tmp_path / "p.yaml"
    p.write_text("""
dice_pick_place:
  ros__parameters:
    speed: 1
    positions_configured: true
    planning_attempts: 5
    joint_names: [joint1, joint2]
    default:
      type: joints
      joints: [0, -0.74, 1, 0.0, 0, 0]
    drop_even:
      pose: [0, 0, 0, 0, 0, 0]
""")
    d = load_params_file(str(p))
    assert d["speed"] == 1.0 and isinstance(d["speed"], float)
    assert d["positions_configured"] is True
    assert d["planning_attempts"] == 5 and isinstance(d["planning_attempts"], int)
    assert d["joint_names"] == ["joint1", "joint2"]
    assert d["default.type"] == "joints"
    assert all(isinstance(v, float) for v in d["default.joints"])
    assert all(isinstance(v, float) for v in d["drop_even.pose"])


def test_shipped_config_loads():
    import os
    from dice_pick_place.logic import load_params_file
    cfg = os.path.join(os.path.dirname(__file__), "..", "config", "pick_place.yaml")
    d = load_params_file(cfg)
    assert d["positions_configured"] is False
    assert len(d["default.joints"]) == 6
