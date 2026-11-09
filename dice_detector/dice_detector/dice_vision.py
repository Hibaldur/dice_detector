"""ROS-independent vision core: find a red die with white pips on a dark background.

Pipeline
--------
1. HSV threshold for red (hue wraps around 0 in OpenCV's 0-179 range).
2. Take the largest, roughly convex red blob as the die and fill it (the pips
   are holes in the red mask, filling the outer contour gives the die region).
3. Inside a slightly eroded die region, threshold "white" (low saturation, high
   value) and keep round blobs of plausible size as pips.
4. Keep only the largest pips (the top face faces the camera, so its pips are the
   biggest and roundest; pips on visible side faces are foreshortened).
5. Value = number of pips. Because all standard pip layouts are point-symmetric,
   the pip centroid is the top-face centre, which is more accurate than the blob
   centre when side faces are visible.

Everything here works on plain numpy images so it can be unit-tested and tuned
offline without ROS.
"""

from dataclasses import dataclass, field, fields
import math

import cv2
import numpy as np


@dataclass
class VisionParams:
    # Red die (OpenCV HSV: H 0-179, S/V 0-255). Red wraps: [0, h_low_max] U [h_high_min, 179]
    red_h_low_max: int = 10
    red_h_high_min: int = 165
    red_s_min: int = 90
    red_v_min: int = 50
    # White pips
    pip_s_max: int = 90
    pip_v_min: int = 150
    # Die blob limits (pixels)
    min_die_area_px: int = 300
    max_die_area_px: int = 250000
    min_die_solidity: float = 0.80
    # Pip limits
    min_pip_circularity: float = 0.55
    pip_min_rel_area: float = 0.004   # pip area / die area
    pip_max_rel_area: float = 0.10
    top_face_pip_ratio: float = 0.45  # keep pips with area >= ratio * largest pip area
    # Morphology
    morph_kernel: int = 5
    die_erode_px: int = 2

    @classmethod
    def from_dict(cls, d):
        kwargs = {}
        for f in fields(cls):
            if f.name in d and d[f.name] is not None:
                kwargs[f.name] = f.type(d[f.name]) if callable(f.type) else d[f.name]
        return cls(**kwargs)


@dataclass
class Pip:
    u: float
    v: float
    radius: float
    area: float
    circularity: float


@dataclass
class DieDetection:
    value: int                 # 1-6, 0 if pips could not be read
    center_px: tuple           # (u, v) top-face centre estimate
    angle_rad: float           # in-image edge direction in [0, pi/2)
    side_px: float             # in-image edge length estimate
    confidence: float
    contour: np.ndarray
    die_mask: np.ndarray       # uint8 0/255, filled die region
    pips: list = field(default_factory=list)
    rejected_pips: list = field(default_factory=list)
    box_points: np.ndarray = None


def red_mask(hsv, p: VisionParams):
    low = cv2.inRange(hsv, (0, p.red_s_min, p.red_v_min), (p.red_h_low_max, 255, 255))
    high = cv2.inRange(hsv, (p.red_h_high_min, p.red_s_min, p.red_v_min), (179, 255, 255))
    mask = cv2.bitwise_or(low, high)
    if p.morph_kernel > 1:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (p.morph_kernel, p.morph_kernel))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    return mask


def white_mask(hsv, p: VisionParams):
    return cv2.inRange(hsv, (0, 0, p.pip_v_min), (179, p.pip_s_max, 255))


def _find_die_contour(mask, p: VisionParams):
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best, best_area = None, 0.0
    for c in contours:
        area = cv2.contourArea(c)
        if area < p.min_die_area_px or area > p.max_die_area_px:
            continue
        hull_area = cv2.contourArea(cv2.convexHull(c))
        if hull_area <= 0 or area / hull_area < p.min_die_solidity:
            continue
        if area > best_area:
            best, best_area = c, area
    return best, best_area


def _find_pips(white, die_area, p: VisionParams):
    contours, _ = cv2.findContours(white, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    min_a = p.pip_min_rel_area * die_area
    max_a = p.pip_max_rel_area * die_area
    good, rejected = [], []
    for c in contours:
        area = cv2.contourArea(c)
        if area < max(min_a, 3.0):
            continue  # noise, ignore silently
        perim = cv2.arcLength(c, True)
        circ = 4.0 * math.pi * area / (perim * perim) if perim > 0 else 0.0
        m = cv2.moments(c)
        if m["m00"] <= 0:
            continue
        u, v = m["m10"] / m["m00"], m["m01"] / m["m00"]
        pip = Pip(u, v, math.sqrt(area / math.pi), area, circ)
        if area <= max_a and circ >= p.min_pip_circularity:
            good.append(pip)
        else:
            rejected.append(pip)
    return good, rejected


def detect_die(bgr, p: VisionParams = None):
    """Detect the single die in a BGR image. Returns DieDetection or None."""
    p = p or VisionParams()
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    rmask = red_mask(hsv, p)
    contour, die_area = _find_die_contour(rmask, p)
    if contour is None:
        return None

    die_mask = np.zeros(rmask.shape, np.uint8)
    cv2.drawContours(die_mask, [contour], -1, 255, thickness=cv2.FILLED)

    inner = die_mask
    if p.die_erode_px > 0:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                      (2 * p.die_erode_px + 1, 2 * p.die_erode_px + 1))
        inner = cv2.erode(die_mask, k)
    white = cv2.bitwise_and(white_mask(hsv, p), inner)
    pips, rejected = _find_pips(white, die_area, p)

    # Keep only the top-face pips (largest ones).
    if pips:
        max_area = max(pp.area for pp in pips)
        top = [pp for pp in pips if pp.area >= p.top_face_pip_ratio * max_area]
        rejected += [pp for pp in pips if pp.area < p.top_face_pip_ratio * max_area]
        pips = top

    rect = cv2.minAreaRect(contour)
    (rcx, rcy), (rw, rh), rangle = rect
    side_px = math.sqrt(die_area)  # robust edge estimate for a top-down square
    angle = math.radians(rangle) % (math.pi / 2.0)

    n = len(pips)
    if 1 <= n <= 6:
        value = n
        center = (float(np.mean([pp.u for pp in pips])), float(np.mean([pp.v for pp in pips])))
    else:
        value = 0
        center = (float(rcx), float(rcy))

    confidence = _confidence(value, pips, rejected)
    return DieDetection(
        value=value,
        center_px=center,
        angle_rad=angle,
        side_px=float(min(side_px, max(rw, rh))),
        confidence=confidence,
        contour=contour,
        die_mask=die_mask,
        pips=pips,
        rejected_pips=rejected,
        box_points=cv2.boxPoints(rect),
    )


def _confidence(value, pips, rejected):
    if value == 0:
        return 0.0
    conf = 1.0
    areas = np.array([pp.area for pp in pips])
    if len(areas) > 1:
        # pips on the same face should be the same size
        cv = float(np.std(areas) / max(np.mean(areas), 1e-6))
        conf -= min(0.4, cv)
    conf -= min(0.4, 0.05 * len(rejected))
    conf -= 0.3 * max(0.0, 0.8 - float(np.mean([pp.circularity for pp in pips])))
    return float(max(0.0, min(1.0, conf)))


def annotate(bgr, det: DieDetection, text_lines=()):
    """Draw the detection on a copy of the image."""
    out = bgr.copy()
    if det is not None:
        cv2.drawContours(out, [det.contour], -1, (0, 255, 255), 2)
        if det.box_points is not None:
            cv2.drawContours(out, [np.intp(det.box_points)], -1, (255, 128, 0), 1)
        for pp in det.rejected_pips:
            cv2.circle(out, (int(pp.u), int(pp.v)), max(2, int(pp.radius)), (128, 128, 128), 1)
        for pp in det.pips:
            cv2.circle(out, (int(pp.u), int(pp.v)), max(2, int(pp.radius)), (0, 255, 0), 2)
        cu, cv_ = int(det.center_px[0]), int(det.center_px[1])
        cv2.drawMarker(out, (cu, cv_), (255, 0, 255), cv2.MARKER_CROSS, 12, 2)
        L = det.side_px * 0.75
        tip = (int(cu + L * math.cos(det.angle_rad)), int(cv_ + L * math.sin(det.angle_rad)))
        cv2.arrowedLine(out, (cu, cv_), tip, (255, 0, 255), 2, tipLength=0.25)
        lines = [f"value={det.value}  conf={det.confidence:.2f}"] + list(text_lines)
    else:
        lines = ["no die"] + list(text_lines)
    y = 24
    for line in lines:
        cv2.putText(out, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(out, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
        y += 24
    return out


def debug_masks(bgr, p: VisionParams):
    """Red mask in red channel, white mask in green channel - useful for tuning."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    out = np.zeros_like(bgr)
    out[:, :, 2] = red_mask(hsv, p)
    out[:, :, 1] = white_mask(hsv, p)
    return out
