import numpy as np
import pytest

from environments.registry import load_episode

pytestmark = pytest.mark.sim


@pytest.mark.parametrize("env,task", [("t701", "t701_cue_transfer"), ("libero", "libero_90/13")])
def test_local_kinematics_readonly(env, task):
    backend = load_episode(env, task, seed=2122636095, init_state_index=2).backend
    try:
        initial = backend.observe()
        data = backend._data if env == "t701" else backend._env.sim.data
        before = [np.asarray(x).copy() for x in (data.qpos, data.qvel, data.ctrl)]
        for arm, pose in initial.proprio["arms"].items():
            current = pose["ee_pos"]
            result = backend.check_reachability(arm, current)
            assert result["reachable"] and result["position_error_m"] < .001, result
            assert not result["collision_checked"]
            assert np.allclose(result["start_xyz"], current, atol=.0001)
            near = [*current[:2], current[2]+.012]
            assert backend.check_reachability(arm, near)["reachable"]
            far = backend.check_reachability(arm, [4., 0., .1])
            assert far["reachable"] is None and far["first_unconfirmed_xyz"]
            if env == "t701":
                # Exposed opposite-pad layout. These test points never enter the controller.
                for height in (.04, .11):
                    assert backend.check_reachability(arm, [.24, 0., height])["reachable"]
                assert backend.check_reachability(arm, [.36, -.018, .04])["reachable"] is None
                pad = backend.check_reachability(arm, [.238, .108, .04])
                assert pad["reachable"] is (True if arm == "robot1" else None)
        for old, now in zip(before, (data.qpos, data.qvel, data.ctrl), strict=True):
            np.testing.assert_array_equal(old, now)
        assert backend.observe().step == initial.step
    finally:
        backend.close()
