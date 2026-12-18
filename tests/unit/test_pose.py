"""Quaternion math checks (wxyz, left multiplication)."""

from __future__ import annotations

import math

import numpy as np
import pytest

from control.pose import is_unit_quat, quat_angle_rad, quat_mul, quat_normalize

pytestmark = pytest.mark.unit

IDENTITY = (1.0, 0.0, 0.0, 0.0)


def z_rotation(deg: float) -> tuple[float, float, float, float]:
    a = math.radians(deg) / 2.0
    return (math.cos(a), 0.0, 0.0, math.sin(a))


def test_identity_mul():
    q = (0.7071, 0.0, 0.0, 0.7071)
    assert np.allclose(quat_mul(IDENTITY, q), np.asarray(q), atol=1e-9)
    assert np.allclose(quat_mul(q, IDENTITY), np.asarray(q), atol=1e-9)


def test_left_multiplication_composes():
    # current: 90 deg about z; delta: 90 deg about z -> target: 180 deg about z
    cur = z_rotation(90)
    delta = z_rotation(90)
    target = quat_normalize(quat_mul(delta, cur))
    assert quat_angle_rad(target) == pytest.approx(math.pi, abs=1e-6)


def test_small_delta_composes_with_current():
    cur = z_rotation(90)
    delta = z_rotation(5)
    expected = quat_normalize(quat_mul(delta, cur))
    got = quat_normalize(quat_mul(delta, np.asarray(cur)))
    assert np.allclose(expected, got, atol=1e-9)


def test_angle_of_90_degree_rotation():
    assert quat_angle_rad(z_rotation(90)) == pytest.approx(math.pi / 2, abs=1e-6)


def test_normalize_rejects_zero():
    with pytest.raises(ValueError):
        quat_normalize((0.0, 0.0, 0.0, 0.0))


def test_is_unit_quat():
    assert is_unit_quat(z_rotation(37.0))
    assert not is_unit_quat((0.9, 0.0, 0.0, 0.0))
    assert not is_unit_quat((float("nan"), 0, 0, 0))
