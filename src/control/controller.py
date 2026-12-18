"""Bounded delta end-effector servo controller (docs/control-contract.md).

The controller validates model-proposed actions against the control profile and
composes absolute targets. It never clamps silently: out-of-bounds or malformed
actions raise ActionRejected with an actionable reason that is returned to the
model as feedback.

v1 decisions frozen here (D-015):
- delta_pos is required to be a 3-vector of finite floats when present; omitted
  means hold position.
- delta_quat (wxyz) may be omitted for pure translations; when present it must
  be a unit quaternion (eps 1e-3) and is left-multiplied onto the current pose.
- gripper follows the arm's declared mode; Phase 0 ships "ratio" (0..1).
- Rejected actions never consume budget and never advance the episode.
"""

from __future__ import annotations

from collections.abc import Mapping
from typing import Any

import numpy as np

from control.pose import is_unit_quat, quat_angle_rad, quat_mul, quat_normalize
from environments.backend import ArmProfile, ArmTarget, ControlProfile


class ActionRejected(Exception):
    """An action was rejected; `reason` is model-facing, actionable feedback."""

    def __init__(self, reason: str):
        super().__init__(reason)
        self.reason = reason


def _check_finite_vec3(value: Any, what: str) -> np.ndarray:
    arr = np.asarray(value, dtype=float) if isinstance(value, (list, tuple)) else None
    if arr is None or arr.shape != (3,) or not np.all(np.isfinite(arr)):
        raise ActionRejected(f"{what}: expected a 3-vector of finite numbers, got {value!r}")
    return arr


def _validate_arm(
    arm_id: str,
    spec: Mapping[str, Any],
    profile: ArmProfile,
    current_pos: tuple[float, float, float],
    current_quat: tuple[float, float, float, float],
    current_gripper: float | None,
) -> ArmTarget:
    if not isinstance(spec, Mapping):
        raise ActionRejected(f"arm {arm_id!r}: expected a mapping of delta fields, got {type(spec).__name__}")

    unknown = set(spec) - {"delta_pos", "delta_quat", "gripper"}
    if unknown:
        raise ActionRejected(
            f"arm {arm_id!r}: unknown field(s) {sorted(unknown)}; allowed: delta_pos, delta_quat, gripper"
        )

    # delta_pos: omitted -> hold position
    delta_pos = np.zeros(3)
    if "delta_pos" in spec and spec["delta_pos"] is not None:
        delta_pos = _check_finite_vec3(spec["delta_pos"], f"arm {arm_id!r}.delta_pos")
        limits = np.asarray(profile.max_delta_pos_m, dtype=float)
        over = np.abs(delta_pos) > limits
        if np.any(over):
            axes = ("x", "y", "z")
            worst = int(np.argmax(np.abs(delta_pos) - limits))
            raise ActionRejected(
                f"arm {arm_id!r}: delta_pos {axes[worst]}-component {delta_pos[worst]:+.4f} m exceeds the "
                f"per-action bound ±{limits[worst]:.4f} m; reduce the step size and retry"
            )

    # delta_quat: omitted -> hold orientation (v1 decision D-015)
    if profile.orientation_lock and "delta_quat" in spec and spec["delta_quat"] is not None:
        # v1.5 (D-030): the task declares no wrist reorientation is needed —
        # the servo holds the current orientation automatically; rejecting
        # (instead of silently ignoring) teaches the model immediately
        raise ActionRejected(
            f"arm {arm_id!r}: orientation is LOCKED for this task — the servo holds the "
            f"grasp orientation automatically (proprio.tilt_deg stays near 0). Remove "
            f"delta_quat and use pure delta_pos translations"
        )
    delta_quat: np.ndarray | None = None
    if "delta_quat" in spec and spec["delta_quat"] is not None:
        raw = spec["delta_quat"]
        arr = np.asarray(raw, dtype=float) if isinstance(raw, (list, tuple)) else None
        if arr is None or arr.shape != (4,) or not np.all(np.isfinite(arr)):
            raise ActionRejected(f"arm {arm_id!r}.delta_quat: expected a 4-vector [w, x, y, z], got {raw!r}")
        if not is_unit_quat(arr):
            raise ActionRejected(
                f"arm {arm_id!r}.delta_quat: must be a unit quaternion (norm 1 ± 1e-3), got norm "
                f"{float(np.linalg.norm(arr)):.6f}"
            )
        angle = quat_angle_rad(arr)
        if angle > profile.max_delta_rot_rad + 1e-9:
            raise ActionRejected(
                f"arm {arm_id!r}: delta_quat rotation {angle:.4f} rad exceeds the per-action bound "
                f"±{profile.max_delta_rot_rad:.4f} rad; reduce the rotation and retry"
            )
        delta_quat = arr

    # gripper: mode-specific validation (Phase 0 ships "ratio")
    gripper_value: float | None = None
    if "gripper" in spec and spec["gripper"] is not None:
        if profile.gripper.mode == "ratio":
            g = spec["gripper"]
            if isinstance(g, bool) or not isinstance(g, (int, float)) or not np.isfinite(g):
                raise ActionRejected(
                    f"arm {arm_id!r}.gripper: ratio mode expects a number in [0, 1], got {g!r}"
                )
            g = float(g)
            if g < 0.0 or g > 1.0:
                raise ActionRejected(
                    f"arm {arm_id!r}.gripper: ratio value {g:.4f} outside [0, 1]; ratio mode is continuous"
                )
            gripper_value = g
        else:
            raise ActionRejected(
                f"arm {arm_id!r}: gripper mode {profile.gripper.mode!r} is not supported in this build; "
                f"supported: 'ratio'"
            )

    target_pos = np.asarray(current_pos, dtype=float) + delta_pos
    target_quat = (
        quat_normalize(quat_mul(delta_quat, np.asarray(current_quat, dtype=float)))
        if delta_quat is not None
        else np.asarray(current_quat, dtype=float)
    )
    return ArmTarget(
        arm_id=arm_id,
        pos=(float(target_pos[0]), float(target_pos[1]), float(target_pos[2])),
        quat_wxyz=(
            float(target_quat[0]),
            float(target_quat[1]),
            float(target_quat[2]),
            float(target_quat[3]),
        ),
        # None preserves the backend's last gripper command (do NOT substitute measured
        # gripper_ratio, which on wide grasped objects e.g. 0.32 would command opening).
        gripper=gripper_value,
    )


def validate_action(
    action: Mapping[str, Any],
    profile: ControlProfile,
    current: Mapping[str, Mapping[str, Any]],
) -> dict[str, ArmTarget]:
    """Validate a model action and compose absolute targets.

    `action` is the raw `act` payload: {"arms": {arm_id: {...}}}.
    `current` maps arm_id -> {"ee_pos", "ee_quat_wxyz", "gripper_ratio"} from
    the latest observation's proprio.
    """
    if not isinstance(action, Mapping):
        raise ActionRejected(
            f"action: expected an object with an 'arms' mapping, got {type(action).__name__}"
        )
    arms = action.get("arms")
    if not isinstance(arms, Mapping):
        raise ActionRejected(
            "action: expected an 'arms' mapping; every configured arm must appear explicitly"
        )

    configured = set(profile.arm_ids)
    proposed = set(arms)
    missing = configured - proposed
    if missing:
        raise ActionRejected(
            f"action: arm(s) {sorted(missing)} are configured but missing from 'arms'; "
            f"every configured arm must appear explicitly (use zero deltas to hold)"
        )
    unknown = proposed - configured
    if unknown:
        raise ActionRejected(
            f"action: unknown arm id(s) {sorted(unknown)}; configured arms: {sorted(configured)}"
        )

    targets: dict[str, ArmTarget] = {}
    for arm_id in profile.arm_ids:
        state = current.get(arm_id)
        if state is None:
            raise ActionRejected(
                f"arm {arm_id!r}: no current state in the latest observation; observe first"
            )
        try:
            cur_pos = tuple(float(v) for v in state["ee_pos"])
            cur_quat = tuple(float(v) for v in state["ee_quat_wxyz"])
        except (KeyError, TypeError, ValueError) as exc:
            raise ActionRejected(
                f"arm {arm_id!r}: latest observation lacks a usable pose ({exc})"
            ) from exc
        if len(cur_pos) != 3 or len(cur_quat) != 4:
            raise ActionRejected(f"arm {arm_id!r}: latest observation pose has the wrong shape")
        cur_gripper = state.get("gripper_ratio")
        targets[arm_id] = _validate_arm(
            arm_id, arms[arm_id], profile.arm(arm_id), cur_pos, cur_quat, cur_gripper
        )
    return targets
