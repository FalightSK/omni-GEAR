"""Independent ray audit of a virtual camera rail. No ray results enter observations."""

import json
import math
from pathlib import Path

import numpy as np
import pytest

from environments.registry import load_episode
from recording.events import EventEmitter
from recording.frames import frames_to_png
from session.rgb import RGBControl
from session.session import Budgets, Session

pytestmark = pytest.mark.sim
EVIDENCE = Path(__file__).resolve().parents[2] / "docs/evidence"


def visible(model, data, view, grid, record):
    import mujoco

    origin = np.asarray(view["pos"])
    right, up = np.array(view["image_right_world"]), np.array(view["image_up_world"])
    slope = math.tan(math.radians(view["fovy_deg"]) / 2)
    result = set()
    record.update(mask="", corners=[])
    for i, point in enumerate(grid):
        ray = point - origin
        height = np.dot(ray, np.cross(up, right)) * slope
        if i in (0, 40, 1640, 1680):
            scale = view["height"] / 2
            record["corners"].append([round(float(x), 6) for x in (
                view["width"]/2 * height + scale * (ray @ right), scale * (height - ray @ up), height)])
        if abs(ray @ up) >= height or abs(ray @ right) >= height * view["width"] / view["height"]:
            record["mask"] += "x"
            continue
        distance = np.linalg.norm(ray)
        hit = mujoco.mj_ray(model, data, origin, ray / distance, None, True, -1, np.zeros(1, np.int32))
        if hit < 0 or hit >= distance:
            result.add(i)
            record["mask"] += "v"
        else:
            record["mask"] += "b"
    assert len(record["mask"]) == 1681 and record["mask"].count("v") == len(result)
    return result


@pytest.mark.parametrize("env", ["libero", "t701"])
@pytest.mark.parametrize("wrist", [False, True], ids=["slide", "wrist"])
def test_loaded_visibility(env, tmp_path, wrist):
    params = json.loads((EVIDENCE / "rgb-m0/loaded-direct.json").read_bytes())[env]
    audit = json.loads((EVIDENCE / "115" / params["record"] / "audit.json").read_bytes())[0]
    info = audit["identity"]
    dual = env == "t701"
    b = load_episode(env, info["task"], info["seed"], init_state_index=info["init_state_index"],
                     rgb_only=True, limit_aware=dual, closed_loop=dual).backend
    try:
        session = Session(b, Budgets(40, 2000, 180), EventEmitter(), rgb_control=True)
        control = RGBControl(session, camera_slide=not wrist, wrist_view=wrist)
        state = control.observe()
        grip = None
        for cmd in audit["commands"][:params["prefix"]]:
            state = control.act(state["frame"], cmd)
            assert state["outcome"] != "rejected"
            if wrist and len(set(state["contacts"])) >= 2 and grip is None:
                grip = session.model_actions_used
                for name, png in frames_to_png(session.last_observation.frames).items():
                    (tmp_path / f"{env}-{name}-grip.png").write_bytes(png)
        assert len(set(state["contacts"])) >= 2
        if dual:
            model, data = b._model, b._data
        else:
            sim = b._env.sim
            model = getattr(sim.model, "_model", sim.model)
            data = getattr(sim.data, "_data", sim.data)
        pose = state["arms"][params["arm"]]
        x, y, z = pose["ee_pos"]
        plane = z - pose["ee_z_above_floor_m"] + .005
        grid = [np.array([x+i*.005, y+j*.005, plane]) for i in range(-20, 21) for j in range(-20, 21)]
        views = ("agentview", "birdview")
        if wrist:
            home = control.calibration
            actions = session.model_actions_used
            records = {}
            sets = []
            for label in ("before", "after"):
                if label == "after":
                    cmd = {params["arm"]: {"wrist_mm": [20, 0]}}
                    original_contacts = set(state["contacts"])
                    state = control.act(state["frame"], cmd)
                    assert state["outcome"] != "rejected" and set(state["contacts"]) == original_contacts
                    assert session.model_actions_used == actions + 1
                    assert all(home[k] == control.calibration[k] for k in views)
                    eye = params["arm"] + "_eye_in_hand"
                    assert math.dist(home[eye]["pos"], control.calibration[eye]["pos"]) > .01
                    assert state["wrist_views"][params["arm"]] == eye
                frames = session.last_observation.frames
                assert set(frames) == set(control.calibration)
                per_view = {}
                for name, png in frames_to_png(frames).items():
                    (tmp_path / f"{env}-{name}-{label}.png").write_bytes(png)
                    per_view[name] = visible(model, data, control.calibration[name], grid,
                                             records.setdefault(f"{name}-{label}", {}))
                external = set.union(*(per_view[k] for k in views))
                all_views = set.union(*per_view.values())
                sets.append(all_views)
                print("WRIST", env, label, grip, {k: len(v) for k, v in per_view.items()},
                      len(external), len(all_views), len(all_views - external), flush=True)
            print("CHANGE", env, len(sets[1]-sets[0]), len(sets[0]-sets[1]), flush=True)
            (tmp_path / f"{env}-wrist.json").write_text(json.dumps(records))
            assert not b._last_depth
            return
        for name in views:
            raw = session.last_observation.frames[name]
            (tmp_path / f"{env}-{name}-home.png").write_bytes(frames_to_png({name: raw})[name])
        records = {}
        base = set.union(*(visible(model, data, control.calibration[k], grid,
                                   records.setdefault(f"{k}-home", {})) for k in views))
        combined = base.copy()
        original = data.qpos.copy()
        actions = session.model_actions_used
        gains = []
        for camera in views:
            for right in (-120, 120):
                shot = control.observe(frame=control.frame, camera=camera, right_mm=right)
                raw = session.last_observation.frames[camera]
                path = tmp_path / f"{env}-{camera}-{right}.png"
                path.write_bytes(frames_to_png({camera: raw})[camera])
                assert shot["arms"] == state["arms"]
                points = visible(model, data, control.calibration[camera], grid,
                                 records.setdefault(f"{camera}-{right}", {}))
                gains.append(len(points - base))
                combined |= points
        print("VISIBILITY", env, len(grid), len(base), gains, len(combined))
        assert len(combined) > len(base)
        (tmp_path / f"{env}-visibility.json").write_text(json.dumps(records))
        assert np.array_equal(data.qpos, original) and session.model_actions_used == actions
        assert not b._last_depth
        denied = control.observe(frame=control.frame, camera=views[0], up_mm=50)
        assert denied["reason"] == "camera_slide_limit"
    finally:
        b.close()
