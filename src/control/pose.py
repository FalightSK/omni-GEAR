"""Numeric utilities for pose composition (world frame, wxyz quaternions).

Pure functions used by the controller and the mock backend; keep them free of
any environment-specific logic.
"""

from __future__ import annotations

import math

import numpy as np


def quat_normalize(q: tuple[float, float, float, float] | np.ndarray) -> np.ndarray:
    """Normalize a wxyz quaternion; raises ValueError on a zero quaternion."""
    arr = np.asarray(q, dtype=float)
    norm = float(np.linalg.norm(arr))
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError(f"zero or non-finite quaternion: {q!r}")
    return arr / norm


def quat_mul(q_left: tuple[float, ...] | np.ndarray, q_right: tuple[float, ...] | np.ndarray) -> np.ndarray:
    """Hamilton product q_left * q_right, both wxyz (left multiplication first)."""
    w1, x1, y1, z1 = (float(v) for v in q_left)
    w2, x2, y2, z2 = (float(v) for v in q_right)
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        dtype=float,
    )


def quat_angle_rad(q: tuple[float, ...] | np.ndarray) -> float:
    """Rotation angle (radians in [0, pi]) represented by a wxyz quaternion."""
    arr = np.asarray(q, dtype=float)
    w = min(1.0, max(-1.0, float(arr[0])))
    return 2.0 * math.acos(w)


def quat_to_rotmat(q: tuple[float, ...] | np.ndarray) -> np.ndarray:
    """wxyz quaternion -> 3x3 rotation matrix (columns = local axes in world)."""
    arr = np.asarray(q, dtype=float)
    n = float(np.linalg.norm(arr))
    if n <= 1e-12:
        raise ValueError(f"zero quaternion: {q!r}")
    w, x, y, z = arr / n
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ]
    )


def quat_from_rotmat(m: np.ndarray) -> np.ndarray:
    """Rotation matrix (3x3) -> wxyz quaternion (columns of m = camera axes)."""
    mm = np.asarray(m, dtype=float)
    trace = float(np.trace(mm))
    if trace > 0:
        s = 0.5 / np.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (mm[2, 1] - mm[1, 2]) * s
        y = (mm[0, 2] - mm[2, 0]) * s
        z = (mm[1, 0] - mm[0, 1]) * s
    elif mm[0, 0] > mm[1, 1] and mm[0, 0] > mm[2, 2]:
        s = 2.0 * np.sqrt(1.0 + mm[0, 0] - mm[1, 1] - mm[2, 2])
        w = (mm[2, 1] - mm[1, 2]) / s
        x = 0.25 * s
        y = (mm[0, 1] + mm[1, 0]) / s
        z = (mm[0, 2] + mm[2, 0]) / s
    elif mm[1, 1] > mm[2, 2]:
        s = 2.0 * np.sqrt(1.0 + mm[1, 1] - mm[0, 0] - mm[2, 2])
        w = (mm[0, 2] - mm[2, 0]) / s
        x = (mm[0, 1] + mm[1, 0]) / s
        y = 0.25 * s
        z = (mm[1, 2] + mm[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + mm[2, 2] - mm[0, 0] - mm[1, 1])
        w = (mm[1, 0] - mm[0, 1]) / s
        x = (mm[0, 2] + mm[2, 0]) / s
        y = (mm[1, 2] + mm[2, 1]) / s
        z = 0.25 * s
    return quat_normalize([w, x, y, z])


def is_unit_quat(q: tuple[float, ...] | np.ndarray, eps: float = 1e-3) -> bool:
    arr = np.asarray(q, dtype=float)
    if arr.shape != (4,) or not np.all(np.isfinite(arr)):
        return False
    return abs(float(np.linalg.norm(arr)) - 1.0) <= eps
