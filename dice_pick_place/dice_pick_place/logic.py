"""ROS-independent helpers for the pick-and-place loop (unit-tested without ROS)."""

import math

# Must match dice_detector_msgs/DiceDetection.DEPTH_NONE
DEPTH_NONE = 2


def rpy_to_quaternion(roll, pitch, yaw):
    """Fixed-axis XYZ roll/pitch/yaw (same as tf2 setRPY) -> (x, y, z, w)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def wrap_pi(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def zone_for_value(value):
    """'even' or 'odd' drop zone for a die face value 1-6."""
    if not 1 <= int(value) <= 6:
        raise ValueError(f"invalid die value {value}")
    return "even" if int(value) % 2 == 0 else "odd"


def grasp_yaw_candidates(die_yaw, base_yaw=0.0):
    """Gripper yaw angles that all grip the die on two opposite faces.

    A cube is symmetric every 90 deg, so if one wrist angle is unreachable
    another may work. Ordered by smallest wrist rotation first.
    """
    cands = [wrap_pi(base_yaw + die_yaw + k * math.pi / 2) for k in (0, 1, -1, 2)]
    out = []
    for c in sorted(cands, key=lambda a: abs(wrap_pi(a - base_yaw))):
        if all(abs(wrap_pi(c - o)) > 1e-6 for o in out):
            out.append(c)
    return out


def in_box(xyz, box_min, box_max):
    return all(lo <= v <= hi for v, lo, hi in zip(xyz, box_min, box_max))


def usable_detection(msg, base_frame, min_confidence=0.0):
    """Return (ok, reason) for a DiceDetection message."""
    if not msg.detected:
        return False, "no die"
    if msg.value < 1 or msg.value > 6:
        return False, "value unreadable"
    if not msg.stable:
        return False, "not stable yet"
    if msg.depth_source == DEPTH_NONE or not msg.header.frame_id:
        return False, "no 3D position"
    if msg.header.frame_id != base_frame:
        return False, f"pose in '{msg.header.frame_id}', expected '{base_frame}'"
    if msg.confidence < min_confidence:
        return False, f"confidence {msg.confidence:.2f} < {min_confidence:.2f}"
    return True, ""
