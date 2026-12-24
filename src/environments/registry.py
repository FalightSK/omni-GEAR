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
        limit_aware=bool(sim_cfg.get("limit_aware", False)),
        closed_loop=bool(sim_cfg.get("closed_loop", False)),
        grip_tracking=bool(sim_cfg.get("grip_tracking", False)),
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


_BUILDERS: dict[str, Callable[[Mapping[str, Any], Mapping[str, Any], int, bool | None], EpisodeBundle]] = {
    "mock": _build_mock,
    "libero": _build_libero,
    "t701": _build_t701,
}


def load_episode(
    env: str,
    task: str,
    seed: int,
    config_root: Path | None = None,
    init_state_index: int = 0,
    depth_images: bool | None = None,
    limit_aware: bool = False,
    closed_loop: bool = False,
    rgb_only: bool = False,
) -> EpisodeBundle:
    """Load environment + task configs and build the adapter.

    Boundary logic (allowed here, nowhere else): the task config must declare
    the environment it belongs to. Environments declaring `task_spec_style:
    raw` take the task string verbatim (e.g. "libero_spatial/0") with no
    per-task YAML file.
    """
    root = Path(config_root) if config_root else DEFAULT_CONFIG_ROOT
    env_cfg = _load_yaml(root / "environments" / f"{env}.yaml")
    if rgb_only:
        if depth_images:
            raise ConfigError("RGB-only sensing excludes depth images")
        obs = dict(env_cfg.get("observation") or {})
        env_cfg = {**env_cfg, "observation": {**obs, "depth": False}}
        depth_images = None
    if closed_loop and not limit_aware:
        raise ConfigError("Closed-loop tracking requires limit-aware control")
    if limit_aware:
        if env != "t701":
            raise ConfigError("Limit-aware joint tracking requires a local T701 simulator")
        env_cfg = {**env_cfg, "sim": {**(env_cfg.get("sim") or {}), "limit_aware": True,
                                      **({"closed_loop": True} if closed_loop else {})}}
        if rgb_only and closed_loop:
            env_cfg["sim"]["grip_tracking"] = True

    if env_cfg.get("task_spec_style") == "raw":
        if not task or "/" not in task:
            raise ConfigError(
                f"environment {env!r} expects raw task specs like '<suite>/<index>', got {task!r}"
            )
        task_cfg = {"spec": task, "init_state_index": init_state_index}
    else:
        task_cfg = _load_yaml(root / "tasks" / f"{task}.yaml")
        declared_env = task_cfg.get("env")
        if declared_env != env:
            raise ConfigError(f"task {task!r} declares env {declared_env!r}, but env {env!r} was requested")

        if env == "t701" and init_state_index:
            if init_state_index < 0:
                raise ConfigError("init_state_index must be nonnegative")
            task_cfg = {**task_cfg, "init_state_index": init_state_index}

    builder = _BUILDERS.get(env)
    if builder is None:
        raise ConfigError(f"unknown environment {env!r}; available: {sorted(_BUILDERS)}")
    bundle = builder(env_cfg, task_cfg, seed, depth_images)
    config = {"environment": env_cfg, "task": task_cfg, "depth_image": bundle.observation_profile.depth_image}
    bundle.config_sha256 = hashlib.sha256(json.dumps(config, sort_keys=True).encode()).hexdigest()
    return bundle
