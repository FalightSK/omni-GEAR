"""Control profiles: builders from validated YAML config dicts.

Profiles are the handshake material (docs/control-contract.md). Building them
is the single place environment configuration becomes typed data; after this
point the rest of the stack never reads YAML.
"""

from __future__ import annotations

from collections.abc import Mapping
from typing import Any

from environments.backend import (
    ArmProfile,
    CameraSpec,
    ConfigError,
    ControlProfile,
    GripperSpec,
    ObservationProfile,
)

GRIPPER_MODES = ("ratio", "open_close", "metric", "hand_targets")


def _finite_float(value: Any, what: str) -> float:
    try:
        f = float(value)
    except (TypeError, ValueError) as exc:
        raise ConfigError(f"{what}: expected a number, got {value!r}") from exc
    if f != f or f in (float("inf"), float("-inf")):
        raise ConfigError(f"{what}: must be finite, got {value!r}")
    return f


def _positive_vec3(value: Any, what: str) -> tuple[float, float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ConfigError(f"{what}: expected a 3-number list, got {value!r}")
    out = tuple(_finite_float(v, what) for v in value)
    if any(v <= 0 for v in out):
        raise ConfigError(f"{what}: entries must be positive, got {value!r}")
    return out  # type: ignore[return-value]


def control_profile_from_config(cfg: Mapping[str, Any]) -> ControlProfile:
    arms_cfg = cfg.get("arms")
    if not isinstance(arms_cfg, dict) or not arms_cfg:
        raise ConfigError("control.arms: must be a non-empty mapping of arm_id -> profile")

    arms: list[ArmProfile] = []
    for arm_id, raw in arms_cfg.items():
        if not isinstance(raw, Mapping):
            raise ConfigError(f"control.arms.{arm_id}: must be a mapping")
        max_pos = _positive_vec3(raw.get("max_delta_pos_m"), f"control.arms.{arm_id}.max_delta_pos_m")
        max_rot = _finite_float(
            raw.get("max_delta_rot_rad", 0.35), f"control.arms.{arm_id}.max_delta_rot_rad"
        )
        if max_rot <= 0:
            raise ConfigError(f"control.arms.{arm_id}.max_delta_rot_rad: must be positive")
        okp_raw = raw.get("orientation_kp")
        okp: float | None = None
        if okp_raw is not None:
            okp = _finite_float(okp_raw, f"control.arms.{arm_id}.orientation_kp")
            if okp <= 0:
                raise ConfigError(f"control.arms.{arm_id}.orientation_kp: must be positive")
        anchor_max_deg = _finite_float(
            raw.get("orientation_anchor_max_deg", 5.0),
            f"control.arms.{arm_id}.orientation_anchor_max_deg",
        )
        if anchor_max_deg <= 0 or anchor_max_deg > 90:
            raise ConfigError(
                f"control.arms.{arm_id}.orientation_anchor_max_deg: must be in (0, 90]"
            )

        gripper_raw = raw.get("gripper")
        if not isinstance(gripper_raw, Mapping):
            raise ConfigError(f"control.arms.{arm_id}.gripper: must be a mapping")
        mode = gripper_raw.get("mode")
        if mode not in GRIPPER_MODES:
            raise ConfigError(
                f"control.arms.{arm_id}.gripper.mode: unknown mode {mode!r}; expected one of {GRIPPER_MODES}"
            )
        tolerance = _finite_float(
            gripper_raw.get("tolerance", 0.05), f"control.arms.{arm_id}.gripper.tolerance"
        )
        if tolerance <= 0:
            raise ConfigError(f"control.arms.{arm_id}.gripper.tolerance: must be positive")

        arms.append(
            ArmProfile(
                arm_id=str(arm_id),
                max_delta_pos_m=max_pos,  # type: ignore[arg-type]
                max_delta_rot_rad=max_rot,
                gripper=GripperSpec(mode=mode, tolerance=tolerance),
                orientation_lock=bool(raw.get("orientation_lock", False)),
                orientation_kp=okp,
                orientation_anchor=bool(raw.get("orientation_anchor", False)),
                orientation_anchor_max_deg=anchor_max_deg,
            )
        )

    return ControlProfile(arms=tuple(arms))


def observation_profile_from_config(cfg: Mapping[str, Any]) -> ObservationProfile:
    cameras_cfg = cfg.get("cameras")
    if not isinstance(cameras_cfg, list) or not cameras_cfg:
        raise ConfigError("observation.cameras: must be a non-empty list")
    names: list[str] = []
    cams: list[CameraSpec] = []
    for i, raw in enumerate(cameras_cfg):
        if not isinstance(raw, Mapping):
            raise ConfigError(f"observation.cameras[{i}]: must be a mapping")
        name = raw.get("name")
        if not isinstance(name, str) or not name:
            raise ConfigError(f"observation.cameras[{i}].name: must be a non-empty string")
        if name in names:
            raise ConfigError(f"observation.cameras[{i}].name: duplicate camera {name!r}")
        names.append(name)
        width = raw.get("width", 160)
        height = raw.get("height", 120)
        if not isinstance(width, int) or not isinstance(height, int) or width <= 0 or height <= 0:
            raise ConfigError(f"observation.cameras[{i}]: width/height must be positive integers")
        cams.append(CameraSpec(name=name, width=width, height=height))

    frame = cfg.get("frame", "world")
    if not isinstance(frame, str) or not frame:
        raise ConfigError("observation.frame: must be a non-empty string")
    depth_raw = cfg.get("depth")
    depth = False
    depth_image = False
    depth_image_cameras: tuple[str, ...] = ()
    if depth_raw is not None:
        if isinstance(depth_raw, bool):
            depth = depth_raw
        elif isinstance(depth_raw, Mapping):
            depth = bool(depth_raw.get("enabled", False))
            depth_image = bool(depth_raw.get("include_image", False))
            raw_dcams = depth_raw.get("image_cameras")
            if raw_dcams is not None:
                if not isinstance(raw_dcams, list) or not all(isinstance(c, str) for c in raw_dcams):
                    raise ConfigError("observation.depth.image_cameras: must be a list of camera names")
                unknown = [c for c in raw_dcams if c not in names]
                if unknown:
                    raise ConfigError(
                        f"observation.depth.image_cameras: unknown camera(s) {unknown}; available: {names}"
                    )
                depth_image_cameras = tuple(raw_dcams)
        else:
            raise ConfigError("observation.depth: must be a boolean or a mapping with 'enabled'")
    return ObservationProfile(
        cameras=tuple(cams),
        frame=frame,
        depth=depth,
        depth_image=depth_image,
        depth_image_cameras=depth_image_cameras,
    )


def budgets_from_config(cfg: Mapping[str, Any]) -> dict[str, float]:
    """Default episode budgets (v1: 40 model actions / 600 native steps / 600 s wall)."""
    out = {
        "model_actions": int(cfg.get("model_actions", 40)),
        "native_steps": int(cfg.get("native_steps", 600)),
        "wall_seconds": _finite_float(cfg.get("wall_seconds", 600.0), "budgets.wall_seconds"),
        "depth_queries": int(cfg.get("depth_queries", 0)),
    }
    for key in ("model_actions", "native_steps"):
        if out[key] <= 0:
            raise ConfigError(f"budgets.{key}: must be positive, got {out[key]}")
    if out["wall_seconds"] <= 0:
        raise ConfigError("budgets.wall_seconds: must be positive")
    if out["depth_queries"] < 0:
        raise ConfigError("budgets.depth_queries: must be >= 0")
    return out
