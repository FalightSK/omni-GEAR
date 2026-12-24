from types import SimpleNamespace

import numpy as np
import pytest

from cli.population import check_views, goal_key, matching_size, numeric_yaw, screen, validate_asset

pytestmark = pytest.mark.unit


def test_camera_preflight_rejects_changed_view_and_depth():
    model = SimpleNamespace(camera_name2id=lambda name: int(name == "birdview"), cam_fovy=[45., 45.])
    data = SimpleNamespace(cam_xmat=np.array([np.eye(3)] * 2), cam_xpos=np.zeros((2, 3)))
    env = SimpleNamespace(sim=SimpleNamespace(model=model, data=data))
    obs, profile = {}, {}
    for name, size in (("agentview", 512), ("birdview", 256)):
        frame = np.zeros((size, size, 3), dtype=np.uint8)
        frame[0] = 1
        obs[name + "_image"] = frame
        profile[name] = dict(pos=[0, 0, 0], image_right_world=[1, 0, 0], image_up_world=[0, 1, 0],
                             fovy_deg=45, width=size, height=size)
    assert check_views(env, obs, [profile])
    assert not check_views(env, {**obs, "birdview_depth": True}, [profile])
    data.cam_xpos[1, 0] += .001
    assert not check_views(env, obs, [profile])


def test_asset_containment(tmp_path):
    folder = tmp_path / "object"
    folder.mkdir()
    xml = folder / "asset.xml"
    (folder / "local.msh").touch()
    (tmp_path / "outside.msh").touch()
    xml.write_text('<mujoco><asset><mesh file="local.msh"/></asset></mujoco>')
    validate_asset(xml)
    for tag in ('<mesh file="../outside.msh"/>', '<include file="local.msh"/>', '<plugin/>'):
        xml.write_text(f"<mujoco>{tag}</mujoco>")
        with pytest.raises(ValueError):
            validate_asset(xml)


def test_numeric_yaw():
    assert numeric_yaw("-1.25") == -1.25
    for token in ("pi", "True", "1e99", "print(1)", "[]"):
        with pytest.raises(ValueError):
            numeric_yaw(token)


def test_matching_deduplicates_both_axes():
    assert matching_size({"a": {1, 2}, "b": {1}, "c": {1}}) == 2
    assert goal_key("(:goal (And (On item_2 tray_1)))") == goal_key("(:goal (on item_7 tray_4))")
    with pytest.raises(ValueError):
        goal_key("(:goal (or (On item_1 tray_2)))")


def test_screen_never_reports_identity(tmp_path):
    old = tmp_path / "baseline"
    old.mkdir()
    (old / "base.bddl").write_text("(:goal (open old_1))")
    for level in ["LEVEL1", "LEVEL2"]:
        folder = tmp_path / level
        folder.mkdir()
        for index, goal in enumerate(["open old_3", "open secret_1", "sideon secret_2 item"]):
            (folder / f"scene_family_1_{index}.bddl").write_text(f"(:objects a - box) (:goal ({goal}))")
    result = screen(tmp_path, old, {"box"}, {"open"})
    assert result["matching_upper_bound"] == 1
    assert result["counts"] == {"prior_goal": 2, "provisional": 2, "predicate_mismatch": 2}
    assert "secret" not in str(result) and not result["qualified"]
    result = screen(tmp_path, old, {"box"}, {"open"}, lambda _: "duplicate_layout")
    assert result["reset_matching"] == 0 and result["records"] == 6
    result = screen(tmp_path, old, {"box"}, {"open"}, lambda _: "reset_ok", representatives=True)
    assert result["reset_matching"] == 1 and result["counts"]["reset_ok"] == 1
    (old / "base.bddl").write_text("(:objects b - box) (:goal (close other))")
    assert screen(tmp_path, old, {"box"}, {"open"})["counts"] == {"excluded_scene": 6}
