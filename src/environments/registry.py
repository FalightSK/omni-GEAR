"""Environment registry: the ONLY place that knows environment names.

Loading maps a benchmark name to its adapter builder (decision D-007: no
environment-name checks deeper in the stack). Configs are YAML files under
configs/environments/ and configs/tasks/.
"""

from __future__ import annotations

import hashlib
import json
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

from control.profiles import budgets_from_config, control_profile_from_config, observation_profile_from_config
from environments.backend import ConfigError, ControlProfile, EpisodeBackend, ObservationProfile

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG_ROOT = REPO_ROOT / "configs"


@dataclass
class EpisodeBundle:
    backend: EpisodeBackend
    control_profile: ControlProfile
    observation_profile: ObservationProfile
    budgets: dict[str, float]
    task_cfg: Mapping[str, Any]
    briefing: dict[str, Any] | None = None
    config_sha256: str = ""


def _load_yaml(path: Path) -> dict[str, Any]:
    if not path.exists():
        raise ConfigError(f"config not found: {path}")
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict):
        raise ConfigError(f"config must be a mapping: {path}")
    return data


def _with_depth_image(obs_cfg: Mapping[str, Any] | None, depth_images: bool | None) -> dict[str, Any]:
    out = dict(obs_cfg or {})
    if depth_images is None:
        return out
    raw_depth = out.get("depth")
    if isinstance(raw_depth, Mapping):
        depth_map = dict(raw_depth)
    elif isinstance(raw_depth, bool):
        depth_map = {"enabled": raw_depth}
    else:
        depth_map = {"enabled": bool(depth_images)}
    depth_map["include_image"] = bool(depth_images)
    out["depth"] = depth_map
    return out


def _build_mock(
    env_cfg: Mapping[str, Any],
    task_cfg: Mapping[str, Any],
    seed: int,
    depth_images: bool | None = None,
) -> EpisodeBundle:
    # Local import keeps the mock optional and the registry importable without it.
    from environments.mock.env import MockBackend, MockTaskConfig

    control_profile = control_profile_from_config(env_cfg.get("control", {}))
    obs_cfg = _with_depth_image(env_cfg.get("observation"), depth_images)
    observation_profile = observation_profile_from_config(
        {**obs_cfg, "frame": env_cfg.get("frame", "world")}
    )
    backend = MockBackend(MockTaskConfig.from_task_cfg(task_cfg), control_profile, observation_profile, seed)
    budgets = budgets_from_config(env_cfg.get("budgets", {}))
    briefing = env_cfg.get("briefing") or None
    return EpisodeBundle(
        backend=backend,
        control_profile=control_profile,
        observation_profile=observation_profile,
        budgets=budgets,
        task_cfg=task_cfg,
        briefing=briefing,
    )


def _build_libero(
    env_cfg: Mapping[str, Any],
    task_cfg: Mapping[str, Any],
    seed: int,
    depth_images: bool | None = None,
) -> EpisodeBundle:
    # Local import keeps the adapter optional outside the WSL `libero` env.
    from environments.libero.backend import LiberoBackend

    control_profile = control_profile_from_config(env_cfg.get("control", {}))
    sim_cfg = env_cfg.get("sim", {}) or {}
    obs_cfg = _with_depth_image(env_cfg.get("observation"), depth_images)
    observation_profile = observation_profile_from_config(
        {**obs_cfg, "frame": str(env_cfg.get("frame", "world"))}
    )

    spec = str(task_cfg.get("spec", "")).strip()
    backend = LiberoBackend(
        task_spec=spec,
        control_profile=control_profile,
        observation_profile=observation_profile,
        seed=seed,
        init_state_index=int(task_cfg.get("init_state_index", 0)),
        control_freq=int(sim_cfg.get("control_freq", 20)),
        horizon=int(sim_cfg.get("horizon", 1000)),
        steps_per_action=int(sim_cfg.get("steps_per_action", 10)),
        # camera size: the per-camera profile entries are the single source of
        # truth (D-022); obs_cfg keys remain as an explicit override
        camera_heights=[
            int(obs_cfg.get("camera_heights", cam.height)) for cam in observation_profile.cameras
        ],
        camera_widths=[
            int(obs_cfg.get("camera_widths", cam.width)) for cam in observation_profile.cameras
        ],
    )
    budgets = budgets_from_config(env_cfg.get("budgets", {}))
    briefing = env_cfg.get("briefing") or None
    return EpisodeBundle(
        backend=backend,
        control_profile=control_profile,
        observation_profile=observation_profile,
        budgets=budgets,
        task_cfg=task_cfg,
        briefing=briefing,
    )


def t701_asset_paths(config: Mapping[str, Any]) -> tuple[Path, Path]:
    """Resolve the configured URDF and mesh paths in the simulator environment."""
    return Path(config["urdf_path"]).expanduser(), Path(config["mesh_dir"]).expanduser()


def _build_t701(
    env_cfg: Mapping[str, Any],
    task_cfg: Mapping[str, Any],
    seed: int,
    depth_images: bool | None = None,
) -> EpisodeBundle:
    # Local import keeps MuJoCo optional outside the WSL `mujoco_t701` env.
    from environments.t701.backend import T701Backend

    control_profile = control_profile_from_config(env_cfg.get("control", {}))
    sim_cfg = env_cfg.get("sim", {}) or {}
    obs_cfg = _with_depth_image(env_cfg.get("observation"), depth_images)
    observation_profile = observation_profile_from_config(
        {**obs_cfg, "frame": str(env_cfg.get("frame", "world"))}
    )
    urdf, meshes = t701_asset_paths(env_cfg)
    backend = T701Backend(
        urdf_path=str(urdf),
        mesh_dir=str(meshes),
        control_profile=control_profile,
        observation_profile=observation_profile,
        task_cfg=task_cfg,
        seed=seed,
        horizon=int(sim_cfg.get("horizon", 1000)),
        steps_per_action=int(sim_cfg.get("steps_per_action", 12)),
    )
    budgets = budgets_from_config(env_cfg.get("budgets", {}))
    briefing = env_cfg.get("briefing") or None
    return EpisodeBundle(
        backend=backend,
        control_profile=control_profile,
        observation_profile=observation_profile,
        budgets=budgets,
        task_cfg=task_cfg,
        briefing=briefing,
    )


def _task_cameras(obs_cfg: dict[str, Any], task_cfg: Mapping[str, Any]) -> dict[str, Any]:
    """Restrict the environment's cameras to a task's optional `cameras` list."""
    wanted = task_cfg.get("cameras")
    if wanted is None:
        return obs_cfg
    if not isinstance(wanted, list) or not wanted or not all(isinstance(c, str) for c in wanted):
        raise ConfigError("task cameras: must be a non-empty list of camera names")
    available = [c.get("name") for c in obs_cfg.get("cameras") or [] if isinstance(c, Mapping)]
    unknown = [c for c in wanted if c not in available]
    if unknown:
        raise ConfigError(f"task cameras: unknown camera(s) {unknown}; available: {available}")
    cams = [c for c in obs_cfg["cameras"] if c.get("name") in wanted]
    cams.sort(key=lambda c: wanted.index(c["name"]))
    out = {**obs_cfg, "cameras": cams}
    depth = obs_cfg.get("depth")
    if isinstance(depth, Mapping) and isinstance(depth.get("image_cameras"), list):
        out["depth"] = {**depth, "image_cameras": [c for c in depth["image_cameras"] if c in wanted]}
    return out


def _build_isaacsim(
    env_cfg: Mapping[str, Any],
    task_cfg: Mapping[str, Any],
    seed: int,
    depth_images: bool | None = None,
) -> EpisodeBundle:
    # Local import: the backend needs rclpy and runs only in the ROS Python.
    from environments.isaacsim.backend import build_isaacsim_backend

    return _build_omnitec(env_cfg, task_cfg, seed, depth_images, build_isaacsim_backend)


def _build_omnitec_mujoco(
    env_cfg: Mapping[str, Any],
    task_cfg: Mapping[str, Any],
    seed: int,
    depth_images: bool | None = None,
) -> EpisodeBundle:
    # Local import: the backend needs mujoco and runs only in the mujoco_omnitec env.
    from environments.omnitec_mujoco.backend import build_omnitec_mujoco_backend

    return _build_omnitec(env_cfg, task_cfg, seed, depth_images, build_omnitec_mujoco_backend)


def _build_omnitec(
    env_cfg: Mapping[str, Any],
    task_cfg: Mapping[str, Any],
    seed: int,
    depth_images: bool | None,
    build_backend: Callable[..., Any],
) -> EpisodeBundle:
    """omnitec-bot (Isaac Sim over ROS 2, or MuJoCo): the same robot, cameras and tasks."""
    control_profile = control_profile_from_config(env_cfg.get("control", {}))
    obs_cfg = _task_cameras(dict(env_cfg.get("observation") or {}), task_cfg)
    if depth_images and not observation_profile_from_config(obs_cfg).depth:
        raise ConfigError("this config has no depth (for Isaac Sim use env 'isaacsim' with a --depth sim)")
    obs_cfg = _with_depth_image(obs_cfg, depth_images)
    observation_profile = observation_profile_from_config(
        {**obs_cfg, "frame": str(env_cfg.get("frame", "robot_base"))}
    )
    backend = build_backend(env_cfg, task_cfg, control_profile, observation_profile, seed)
    briefing = env_cfg.get("briefing") or None
    task_briefing = task_cfg.get("briefing")
    if briefing is not None and isinstance(task_briefing, Mapping):
        briefing = {**briefing, "task": dict(task_briefing)}
    return EpisodeBundle(
        backend=backend,
        control_profile=control_profile,
        observation_profile=observation_profile,
        budgets=budgets_from_config(env_cfg.get("budgets", {})),
        task_cfg=task_cfg,
        briefing=briefing,
    )


_BUILDERS: dict[str, Callable[[Mapping[str, Any], Mapping[str, Any], int, bool | None], EpisodeBundle]] = {
    "mock": _build_mock,
    "libero": _build_libero,
    "t701": _build_t701,
    "isaacsim": _build_isaacsim,
    "isaacsim_rgb": _build_isaacsim,
    "omnitec_mujoco": _build_omnitec_mujoco,
}


def load_episode(
    env: str,
    task: str,
    seed: int,
    config_root: Path | None = None,
    init_state_index: int = 0,
    depth_images: bool | None = None,
) -> EpisodeBundle:
    """Load environment + task configs and build the adapter.

    Boundary logic (allowed here, nowhere else): the task config must declare
    the environment it belongs to. Environments declaring `task_spec_style:
    raw` take the task string verbatim (e.g. "libero_spatial/0") with no
    per-task YAML file.
    """
    root = Path(config_root) if config_root else DEFAULT_CONFIG_ROOT
    env_cfg = _load_yaml(root / "environments" / f"{env}.yaml")

    if env_cfg.get("task_spec_style") == "raw":
        if not task or "/" not in task:
            raise ConfigError(
                f"environment {env!r} expects raw task specs like '<suite>/<index>', got {task!r}"
            )
        task_cfg = {"spec": task, "init_state_index": init_state_index}
    else:
        task_cfg = _load_yaml(root / "tasks" / f"{task}.yaml")
        declared_env = task_cfg.get("env")
        # An environment variant may run another environment's tasks (e.g. isaacsim_rgb -> isaacsim).
        if declared_env not in (env, env_cfg.get("task_env")):
            raise ConfigError(f"task {task!r} declares env {declared_env!r}, but env {env!r} was requested")

    builder = _BUILDERS.get(env)
    if builder is None:
        raise ConfigError(f"unknown environment {env!r}; available: {sorted(_BUILDERS)}")
    bundle = builder(env_cfg, task_cfg, seed, depth_images)
    config = {"environment": env_cfg, "task": task_cfg, "depth_image": bundle.observation_profile.depth_image}
    bundle.config_sha256 = hashlib.sha256(json.dumps(config, sort_keys=True).encode()).hexdigest()
    return bundle
