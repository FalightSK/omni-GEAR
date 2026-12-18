"""Sim tier: omnitec-bot in MuJoCo (env omnitec_mujoco), no LLM.

Needs the GPT-Gear-IsaacSim checkout (URDF, meshes, layout module) and the mujoco_omnitec env:

    MUJOCO_GL=egl PYTHONPATH=src ~/miniconda3/envs/mujoco_omnitec/bin/python \\
        -m pytest tests/sim/test_omnitec_mujoco.py -q
"""

from __future__ import annotations

import numpy as np
import pytest

from environments.backend import ArmTarget
from environments.registry import load_episode

pytestmark = pytest.mark.sim

pytest.importorskip("mujoco")
pytest.importorskip("scipy")


def _episode(task: str, seed: int):
    try:
        return load_episode("omnitec_mujoco", task, seed=seed).backend
    except Exception as exc:  # noqa: BLE001 - a missing GPT-Gear-IsaacSim checkout skips the tier
        if "isaacsim_root" in str(exc) or "not found" in str(exc):
            pytest.skip(f"GPT-Gear-IsaacSim workspace unavailable: {exc}")
        raise


class _Driver:
    """Scripted pick and place through backend.execute, in <= 2 cm steps (like bounded acts)."""

    def __init__(self, backend):
        self.b = backend
        self.arm = backend.active_arm
        self.other = "left" if self.arm == "right" else "right"

    def go(self, pos, grip, step=0.02):
        pos = np.asarray(pos, float)
        while True:
            p = self.b.observe().proprio["arms"]
            cur = np.asarray(p[self.arm]["ee_pos"])
            d = pos - cur
            n = float(np.linalg.norm(d))
            tgt = pos if n <= step else cur + d / n * step
            hold = p[self.other]
            res = self.b.execute({
                self.arm: ArmTarget(self.arm, tuple(tgt), tuple(p[self.arm]["ee_quat_wxyz"]), grip),
                self.other: ArmTarget(self.other, tuple(hold["ee_pos"]), tuple(hold["ee_quat_wxyz"]), 0.0),
            })
            moved = float(np.linalg.norm(np.asarray(res.arms[self.arm].ee_pos) - cur))
            if n <= step or (not res.arms[self.arm].completed and moved < 1e-3):
                return

    def pick_place(self, src, dst, lift=0.10):
        s = np.asarray(self.b.sim.object_poses()[src][:3])
        dst = np.asarray(dst, float)
        self.go(s + [0, 0.045, 0.065], 0.0)  # behind and above, along the 45 deg approach
        self.go(s + [0, 0.005, 0.0], 0.0)
        self.go(s + [0, 0.005, 0.0], 1.0)
        self.go(s + [0, 0.005, lift - s[2]], 1.0)
        self.go([dst[0], dst[1] + 0.005, lift], 1.0)
        self.go([dst[0], dst[1] + 0.005, dst[2] + 0.004], 1.0)
        self.go([dst[0], dst[1] + 0.005, dst[2] + 0.004], 0.0)
        self.go([dst[0], dst[1] + 0.06, dst[2] + 0.05], 0.0)


@pytest.mark.parametrize("seed", [0, 25, 31])  # front, centre and centre_side layouts
def test_scripted_stack_succeeds(seed):
    b = _episode("omnitec_mujoco_stackbox", seed)
    try:
        assert not b.ended()
        blue = np.asarray(b.sim.object_poses()["blue"][:3])
        _Driver(b).pick_place("red", blue + [0, 0, 0.04])
        assert b.ended() and b.status()["success"]
        red = b.sim.object_poses()["red"]
        assert red[2] == pytest.approx(0.05, abs=0.01)
    finally:
        b.close()


def test_scripted_boxinbox_succeeds():
    b = _episode("omnitec_mujoco_boxinbox", 0)
    try:
        drv = _Driver(b)
        tray = np.asarray(b.sim.object_poses()["tray"][:3])
        drv.pick_place("red", tray + [0.0, 0.025, 0.03])
        tray = np.asarray(b.sim.object_poses()["tray"][:3])
        drv.pick_place("green", tray + [0.0, -0.025, 0.03])
        assert b.ended() and b.status()["success"]
    finally:
        b.close()


def test_depth_hits_the_box_top_and_segmentation_marks_the_robot():
    b = _episode("omnitec_mujoco_stackbox", 0)
    try:
        b.observe()
        cam = f"{b.active_arm}_wrist_camera"
        meta = b._cam_meta[cam]
        k, pose = meta["k"], meta["pose"]
        red = np.asarray(b.sim.object_poses()["red"][:3])
        c = (red - pose[:3, 3]) @ pose[:3, :3]  # GL camera frame
        u = int(round(k[0, 0] * c[0] / -c[2] + k[0, 2] - 0.5))
        v = int(round(k[1, 1] * -c[1] / -c[2] + k[1, 2] - 0.5))
        out = b.depth_query(cam, {"x0": u - 3, "y0": v - 3, "x1": u + 4, "y1": v + 4})
        top = red[2] + 0.02  # the wrist camera sees the box's top face
        assert out["center_3d"][2] == pytest.approx(top, abs=0.003)
        assert np.linalg.norm(np.subtract(out["center_3d"][:2], red[:2])) < 0.012
        assert out["center_on_robot"] is False and out["on_robot_source"] == "segmentation"
        seg = b._seg["scene_camera"]
        vs, us = np.nonzero(seg)
        i = len(us) // 2
        on = b.depth_query("scene_camera", {"x0": int(us[i]), "y0": int(vs[i]), "x1": int(us[i]) + 1,
                                            "y1": int(vs[i]) + 1})
        assert on["center_on_robot"] is True
    finally:
        b.close()


def test_live_frames_stream_while_an_arm_moves():
    b = _episode("omnitec_mujoco_stackbox", 0)
    try:
        frames = []
        b.set_live_frame_callback(lambda step, fr: frames.append(sorted(fr)))
        p = b.observe().proprio["arms"]
        up = {a: tuple(np.add(p[a]["ee_pos"], [0, 0, 0.02])) for a in p}
        b.execute({a: ArmTarget(a, up[a], tuple(p[a]["ee_quat_wxyz"]), 0.0) for a in p})
        assert len(frames) >= 2  # during the move, plus the capture after it
        assert frames[0] == ["left_wrist_camera", "right_wrist_camera", "scene_camera"]
    finally:
        b.close()
