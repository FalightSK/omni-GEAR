"""RGB geometry. Only calibrated rays and user-selected image correspondences enter here."""

from __future__ import annotations

import math

import numpy as np


def _unit(v):
    norm = np.linalg.norm(v)
    if not math.isfinite(norm) or norm < 1e-8:
        raise ValueError("degenerate_ray")
    return v / norm


def _ray(camera, point):
    w, h = camera["width"], camera["height"]
    u, v = point["pixel"]
    if not all(type(n) is int for n in (w, h, u, v)) or not (0 <= u < w and 0 <= v < h):
        raise ValueError("invalid_pixel")
    fov = camera["fovy_deg"]
    if not 0 < fov < 180:
        raise ValueError("invalid_intrinsics")
    focal = h / (2 * math.tan(math.radians(fov) / 2))
    origin, right, up = np.asarray(
        [camera["pos"], camera["image_right_world"], camera["image_up_world"]], dtype=float
    )
    if origin.shape != (3,) or not np.isfinite([origin, right, up]).all():
        raise ValueError("invalid_calibration")
    if not np.allclose(np.array([right, up]) @ np.array([right, up]).T, np.eye(2), atol=.003):
        raise ValueError("invalid_axes")
    forward = _unit(np.cross(up, right))
    direction = forward + ((u + .5 - w / 2) * right - (v + .5 - h / 2) * up) / focal
    return origin, _unit(direction), focal


def estimate(cameras, points):
    """One ray is relative. Two simultaneous views must refer to the same static feature."""
    try:
        if not isinstance(points, list) or len(points) not in (1, 2):
            raise ValueError("expected_one_or_two_views")
        rays = [_ray(cameras[p["camera"]], p) for p in points]
        a, u, f = rays[0]
        relative = {"kind": "relative", "ray": u.tolist(), "origin": a.tolist(), "xyz": None,
                    "metric_scale_validated": False}
        if len(rays) == 1:
            return {**relative, "reason": "single_ray"}
        b, v, g = rays[1]
        sine = float(np.linalg.norm(np.cross(u, v)))
        if sine < .15 or np.linalg.norm(b - a) < .02:
            return {**relative, "reason": "weak_parallax"}
        ta, tb = np.linalg.lstsq(np.column_stack((u, -v)), b - a, rcond=None)[0]
        if min(ta, tb) < .15 or max(ta, tb) > 3:
            raise ValueError("outside_calibrated_range")
        x, y = a + ta * u, b + tb * v
        gap = float(np.linalg.norm(x - y))
        # Sensitivity to a one-pixel error per view, not calibrated confidence or path clearance.
        sensitivity = float((ta / f + tb / g) / sine)
        if gap > min(.015, ta / f + tb / g + .003):
            raise ValueError("inconsistent_rays")
        return {"kind": "metric", "method": "triangulation", "xyz": ((x + y) / 2).tolist(),
                "metric_scale_validated": True, "ray_gap_m": gap,
                "pixel_sensitivity_m": sensitivity, "confidence_interval_m": None}
    except (KeyError, TypeError, OverflowError, ValueError, np.linalg.LinAlgError) as exc:
        return {"kind": "unavailable", "xyz": None, "metric_scale_validated": False,
                "reason": str(exc) if isinstance(exc, ValueError) else "invalid_camera_or_point"}


def image_xy(camera):
    """Approximate world-axis directions at image center, independent of scene contents."""
    try:
        basis = np.asarray([camera["image_right_world"], camera["image_up_world"]], dtype=float)
    except (KeyError, TypeError, ValueError, OverflowError):
        return "unknown"
    if (basis.shape != (2, 3) or not np.isfinite(basis).all()
            or not np.allclose(basis @ basis.T, np.eye(2), atol=.003)):
        return "unknown"
    directions = ("right", "up-right", "up", "up-left", "left", "down-left", "down", "down-right")
    labels = []
    for axis, (right, up) in zip("XY", basis.T[:2], strict=True):
        if math.hypot(right, up) < .25:
            labels.append(f"±{axis} unclear")
            continue
        index = round(math.atan2(up, right) * 4 / math.pi)
        labels.append(f"+{axis} {directions[index % 8]} -{axis} {directions[(index + 4) % 8]}")
    return ", ".join(labels)


def height_view(name):
    return name in ("birdview", "wrist") or name.endswith("_eye_in_hand")


def vertical_gap(obs, arm, camera, target_height_mm=None):
    """Compare observed EE reference height with a model-estimated target interval."""
    if not height_view(camera) or camera not in obs.frames:
        return {"kind": "unavailable", "reason": "use_visible_wrist_or_birdview"}
    arms = obs.proprio["arms"]
    if arm not in arms:
        return {"kind": "unavailable", "reason": "unknown_arm"}
    z = arms[arm].get("ee_z_above_floor_m")
    if type(z) not in (float, int) or not math.isfinite(z):
        return {"kind": "unavailable", "reason": "missing_surface_reference"}
    height = round(z * 1000, 1)
    result = {"arm": arm, "camera": camera, "ee_above_surface_mm": height}
    if target_height_mm is None:
        return {**result, "kind": "surface_only", "gap_mm": None}
    if (not isinstance(target_height_mm, list) or len(target_height_mm) != 2
            or not all(type(v) in (float, int) and math.isfinite(v) for v in target_height_mm)
            or target_height_mm[0] > target_height_mm[1]):
        return {"kind": "unavailable", "reason": "expected_height_range_mm_low_high"}
    low, high = target_height_mm
    return {**result, "kind": "estimated_z_gap", "target_source": "model_estimate",
            "gap_mm": [round(height-high, 1), round(height-low, 1)],
            "meaning": "Positive = EE above target. No XY alignment or fingertip clearance implied."}
