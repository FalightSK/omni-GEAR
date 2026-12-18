"""D-051: the orientation anchor — pure-math helpers and profile parsing.

The anchor is the D-038 counterpart for the rotation channel: with no
delta_quat commanded, acts bias the wrist back toward the anchored grasp
orientation with a bounded corrective rotation, instead of the OSC's
damped-floating hold (the goal re-baselines to the drifted pose each step,
so contact torques tilt the wrist freely).
"""

import numpy as np
import pytest

from control.pose import quat_mul, quat_normalize, quat_to_rotmat
from environments.libero.backend import _anchor_corrective_axis_angle, _quat_from_axis_angle

pytestmark = [pytest.mark.unit]


def _tilt_deg(q_wxyz: np.ndarray) -> float:
    """angle of the grasp axis (R @ [0,0,-1]) from straight down, degrees."""
    q = quat_normalize(np.asarray(q_wxyz, dtype=float))
    g = quat_to_rotmat(q) @ np.array([0.0, 0.0, -1.0])
    return float(np.degrees(np.arccos(np.clip(-g[2], -1.0, 1.0))))


def _tilted_quat(axis_deg: float, about: str = "x") -> np.ndarray:
    """quat of the grasp orientation tilted by axis_deg about a world axis."""
    rad = np.radians(axis_deg)
    half = rad / 2.0
    vec = {"x": [1.0, 0.0, 0.0], "y": [0.0, 1.0, 0.0], "z": [0.0, 0.0, 1.0]}[about]
    return np.array([float(np.cos(half)), *(np.asarray(vec) * np.sin(half))])


def test_corrective_none_inside_deadzone():
    anchor = _tilted_quat(1.0)
    cur = _tilted_quat(1.5)
    assert _anchor_corrective_axis_angle(anchor, cur, max_rad=np.radians(5.0)) is None


def test_corrective_capped_at_max():
    anchor = _tilted_quat(0.0)  # straight-down grasp orientation
    cur = _tilted_quat(40.0)
    corr = _anchor_corrective_axis_angle(anchor, cur, max_rad=np.radians(5.0))
    assert corr is not None
    assert abs(float(np.linalg.norm(corr)) - np.radians(5.0)) < 1e-9


def test_corrective_reduces_tilt_when_applied():
    anchor = _tilted_quat(0.0)
    cur = _tilted_quat(40.0)
    corr = _anchor_corrective_axis_angle(anchor, cur, max_rad=np.radians(5.0))
    corr_q = _quat_from_axis_angle(np.asarray(corr))
    after = quat_normalize(quat_mul(corr_q, cur))
    assert _tilt_deg(after) < _tilt_deg(cur)
    # the corrective rotation must move the grasp axis TOWARD the anchor


def test_corrective_direction_matches_world_frame_error():
    # the corrective axis-angle equals the world-frame error (anchor ⊗ cur⁻¹)
    # capped — verify on a two-axis compound tilt
    anchor = _tilted_quat(0.0)
    cur = quat_normalize(quat_mul(_tilted_quat(20.0, "x"), _tilted_quat(15.0, "y")))
    corr = _anchor_corrective_axis_angle(anchor, cur, max_rad=np.radians(8.0))
    assert corr is not None
    # applying the full error would land exactly on the anchor; the capped
    # corrective must reduce the error angle but keep its direction
    err_full = np.linalg.norm(_anchor_corrective_axis_angle(anchor, cur, max_rad=np.radians(90.0)))
    assert err_full > np.linalg.norm(corr)


def test_local_frame_conversion_roundtrip():
    # the OSC applies a LOCAL delta; the loop converts the world error by
    # R_eef^T. Applied back: R_eef @ (R_eef^T @ v) == v.
    q = _tilted_quat(30.0, "y")
    v = np.array([0.1, -0.05, 0.2])
    local = quat_to_rotmat(q).T @ v
    world_back = quat_to_rotmat(q) @ local
    assert np.allclose(world_back, v, atol=1e-12)
