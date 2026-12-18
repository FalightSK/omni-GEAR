"""Live Isaac Sim over ROS 2: one reset and one small lift through the real backend.

Opt-in only, because it RESETS the running sim: set OMNI_GEAR_ISAACSIM_LIVE=1 and run in the ROS Python
with an idle `omnitec_stack_env.py --scene stack` on $OMNITEC_ROS_NAMESPACE (default /omnitec_bot):

    source /opt/ros/jazzy/setup.bash
    export PYTHONPATH=src:$PYTHONPATH
    export OMNI_GEAR_ISAACSIM_LIVE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
    /usr/bin/python3 -m pytest tests/sim/test_isaacsim_ros.py -q

(ROS's launch_testing pytest plugins break the system pytest; PYTEST_DISABLE_PLUGIN_AUTOLOAD avoids them.)
"""

from __future__ import annotations

import os

import pytest

pytestmark = pytest.mark.sim

if os.environ.get("OMNI_GEAR_ISAACSIM_LIVE") != "1":
    pytest.skip("set OMNI_GEAR_ISAACSIM_LIVE=1 to reset and drive a live Isaac Sim", allow_module_level=True)
pytest.importorskip("rclpy")

from environments.backend import ArmTarget  # noqa: E402
from environments.registry import load_episode  # noqa: E402


def test_reset_observe_and_lift():
    bundle = load_episode("isaacsim", "isaacsim_stackbox", seed=0)
    backend = bundle.backend
    try:
        obs = backend.observe()
        assert set(obs.frames) == {"scene_camera", "left_wrist_camera", "right_wrist_camera"}
        arm = backend.status()["active_arm"]
        start = obs.proprio["arms"][arm]
        targets = {
            a: ArmTarget(a, tuple(p["ee_pos"]), tuple(p["ee_quat_wxyz"]), None)
            for a, p in obs.proprio["arms"].items()
        }
        x, y, z = start["ee_pos"]
        targets[arm] = ArmTarget(arm, (x, y, z + 0.02), tuple(start["ee_quat_wxyz"]), None)
        res = backend.execute(targets)
        assert res.native_steps == 1
        assert res.arms[arm].ee_pos[2] - z > 0.012
        assert not backend.ended()
        assert "scene_gt" in backend.result()
        if backend.observation_profile.depth:  # env isaacsim: the sim must run with --depth
            backend.observe()
            out = backend.depth_query("scene_camera", {"x0": 250, "y0": 300, "x1": 262, "y1": 312})
            assert out["step"] == 1 and out["valid_fraction"] > 0.9
            assert -0.02 < out["center_3d"][2] < 0.5  # on or above the table, in the base frame
    finally:
        backend.close()
