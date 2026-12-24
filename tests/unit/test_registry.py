"""Registry: YAML loading, boundary checks, budgets defaults."""

from __future__ import annotations

from pathlib import Path

import pytest

from environments.backend import ConfigError
from environments.registry import load_episode

pytestmark = pytest.mark.unit

CONFIG_ROOT = Path(__file__).resolve().parents[2] / "configs"


def test_load_mock_bundle():
    bundle = load_episode("mock", "mock_pick_place", seed=0, config_root=CONFIG_ROOT)
    assert bundle.backend.identity["benchmark"] == "mock"
    assert bundle.control_profile.arm_ids == ("robot0",)
    assert bundle.observation_profile.camera_names == ("third_person", "wrist")
    assert bundle.budgets == {
        "model_actions": 40,
        "native_steps": 600,
        "wall_seconds": 600.0,
        "depth_queries": 40,
    }


def test_unknown_env_rejected():
    with pytest.raises(ConfigError):
        load_episode("nonexistent_env", "mock_pick_place", seed=0, config_root=CONFIG_ROOT)


def test_unknown_task_rejected():
    with pytest.raises(ConfigError):
        load_episode("mock", "nonexistent_task", seed=0, config_root=CONFIG_ROOT)


def test_task_env_mismatch_rejected(tmp_path):
    tasks = tmp_path / "tasks"
    tasks.mkdir(parents=True)
    (tasks / "wrong_home.yaml").write_text("env: robodojo\ntask: wrong_home\n", encoding="utf-8")
    with pytest.raises(ConfigError):
        load_episode("mock", "wrong_home", seed=0, config_root=tmp_path)


def test_t701_depth_helpers_and_missing_runtime_error():
    import numpy as np

    from environments.t701.backend import _fg_metrics, _pixel_rays_world

    # Back-projection of center pixel (0.5 height, 0.5 width) at 1 m depth looks along -Z_cam = world -Z
    cam_pos = np.array([0.2, -0.2, 1.0])
    cam_mat = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    depth = np.ones((10, 10), dtype=float)
    pts = _pixel_rays_world(cam_pos, cam_mat, 45.0, 10, 10, depth, np.array([5]), np.array([5]))
    assert abs(pts[0, 2] - 0.0) < 1e-6

    # Foreground mask detects object centroid and border clip direction
    grid = np.zeros((16, 16, 3), dtype=float)
    grid[:4, :, 2] = 0.04
    fg_c, solid, shift = _fg_metrics(grid, 256, 256, floor_z=0.0)
    assert fg_c is not None and solid is True and shift == [0, -128]

    with pytest.raises(ConfigError):
        load_episode("t701", "t701_pick_place", seed=0, config_root=CONFIG_ROOT)


def test_config_fingerprint_tracks_effective_depth():
    plain = load_episode("mock", "mock_pick_place", seed=0)
    other = load_episode("mock", "mock_pick_place", seed=1, depth_images=False)
    depth = load_episode("mock", "mock_pick_place", seed=0, depth_images=True)
    assert len(plain.config_sha256) == 64
    assert plain.config_sha256 == other.config_sha256 != depth.config_sha256


def test_libero_camera_dimensions_follow_each_profile_entry(monkeypatch):
    from environments.libero import backend

    monkeypatch.setattr(backend, "LiberoBackend", lambda **kwargs: kwargs)
    bundle = load_episode("libero", "libero_object/1", seed=0, config_root=CONFIG_ROOT)
    assert bundle.backend["camera_heights"] == [512, 256, 256]
    assert bundle.backend["camera_widths"] == [512, 256, 256]


def test_t701_asset_paths_resolve_home_and_preserve_absolute_paths(tmp_path):
    from environments.registry import t701_asset_paths

    paths = t701_asset_paths({"urdf_path": "~/robot.urdf", "mesh_dir": str(tmp_path)})
    assert paths == (Path.home() / "robot.urdf", tmp_path)


def test_indexed_robot_states_are_replayable_without_changing_state_zero(monkeypatch):
    from environments.t701 import backend

    monkeypatch.setattr(backend, "T701Backend", lambda **kwargs: kwargs)
    original = load_episode("t701", "t701_pick_place", seed=0)
    second = load_episode("t701", "t701_pick_place", seed=0, init_state_index=1)
    assert "init_state_index" not in original.backend["task_cfg"]
    assert second.backend["task_cfg"]["init_state_index"] == 1
    assert second.config_sha256 != original.config_sha256
    with pytest.raises(ConfigError):
        load_episode("t701", "t701_pick_place", seed=0, init_state_index=-1)


def test_grip_tracking_isolated_from_legacy_replays(monkeypatch):
    from environments.t701 import backend

    monkeypatch.setattr(backend, "T701Backend", lambda **kwargs: kwargs)
    options = dict(seed=0, limit_aware=True, closed_loop=True)
    legacy = load_episode("t701", "t701_pick_place", **options)
    rgb = load_episode("t701", "t701_pick_place", **options, rgb_only=True)
    assert not legacy.backend["grip_tracking"] and rgb.backend["grip_tracking"]
    assert legacy.config_sha256 != rgb.config_sha256


def test_sorting_colors_follow_state_without_changing_the_tray(monkeypatch):
    from environments.t701 import backend

    monkeypatch.setattr(backend, "T701Backend", lambda **kwargs: kwargs)
    tray = load_episode("t701", "t701_pick_place", seed=0)
    assert backend._matching_colors(tray.task_cfg, 0) is None
    sort = load_episode("t701", "t701_sort_pads", seed=0)
    colors = backend._matching_colors(sort.task_cfg, 0)
    assert sort.config_sha256 != tray.config_sha256 and colors.shape == (2, 3)
    assert (backend._matching_colors(sort.task_cfg, 1) == colors[::-1]).all()
    assert (backend._matching_colors(sort.task_cfg, 2) == colors).all()


@pytest.mark.parametrize("colors", [[], [[0, 1, 0]] * 2, [[2, 0, 0], [0, 1, 0]], [["a"], []]])
def test_matching_pads_require_two_valid_colors(colors):
    from environments.t701.backend import _matching_colors

    with pytest.raises(ConfigError):
        _matching_colors({"matching_pad_colors_rgb": colors}, 0)


def test_parcel_geometry_uses_full_dimensions_and_state_yaw():
    from math import pi

    from environments.t701.backend import _parcel_geometry

    cfg = {"parcel_dimensions_m": [[0.03, 0.04, 0.05]]*2, "parcel_yaw_deg": [[0, 0], [30, -90]]}
    size, yaw = _parcel_geometry(cfg, 1)
    assert size[0].tolist() == pytest.approx([0.015, 0.020, 0.025])
    assert yaw.tolist() == pytest.approx([pi/6, -pi/2])
    for invalid in ({"parcel_dimensions_m": [[0, 1, 1]]*2}, {"parcel_yaw_deg": []}):
        with pytest.raises(ConfigError):
            _parcel_geometry(invalid, 0)


def test_stack_layout_crosses_sides_goal_and_requested_order(monkeypatch):
    from environments.t701 import backend
    from environments.t701.stack import StackLayout

    monkeypatch.setattr(backend, "T701Backend", lambda **kwargs: kwargs)
    task = load_episode("t701", "t701_box_on_box", seed=0).task_cfg
    changed = load_episode("t701", "regression/changed_stack_heights", seed=0).task_cfg
    assert changed == {
        **task, "task": "regression/changed_stack_heights",
        "parcel_dimensions_m": [[0.040, 0.040, 0.032], [0.040, 0.040, 0.048]],
    }
    cases = [StackLayout.load(task["stack"], i) for i in range(8)]
    assert len({(s.names[0], s.base, tuple(s.target)) for s in cases}) == 8
    for a, b in ((0, 2), (1, 3), (4, 6), (5, 7)):
        assert cases[a].names == cases[b].names and cases[a].base != cases[b].base
        assert (cases[a].target == cases[b].target).all()
    stack = task["stack"]
    for invalid in (None, {}, dict(stack, layouts=[]),
                    dict(stack, layouts=[["orange", "red", "right"]]),
                    dict(stack, targets={"right": [0, 0, 0], "left": [0, 0, 0]})):
        with pytest.raises(ConfigError):
            StackLayout.load(invalid, 0)
