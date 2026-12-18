"""Scripted `pai run` client: policy choice and the ground-truth-free motion check."""

from __future__ import annotations

import pytest

from driver.replay import MOTION_CHECK_WAYPOINTS, MotionCheckPolicy, _has_scene_facts

pytestmark = pytest.mark.unit


def _drive(policy: MotionCheckPolicy, ee: list[float], *, stall_axis: int | None = None, limit: int = 200):
    """Apply each delta perfectly (optionally pinning one axis) until the policy holds."""
    actions = []
    for _ in range(limit):
        action = policy.next_action(ee, {})
        if action["hold"]:
            return actions, ee
        actions.append(action["arm"])
        ee = [ee[i] + (0.0 if i == stall_axis else action["arm"]["delta_pos"][i]) for i in range(3)]
    raise AssertionError("motion check never finished")


def test_scene_facts_select_pick_place_only_for_mock_style_status():
    assert _has_scene_facts({"backend": {"cube_pos": [0, 0, 0], "target": [0, 0, 0], "attached": False}})
    assert not _has_scene_facts({"backend": {"task_name": "libero_spatial/0", "success": False}})
    assert not _has_scene_facts({})


def test_motion_check_visits_waypoints_within_bounds_and_returns_to_start():
    start = [0.1, -0.2, 1.0]
    policy = MotionCheckPolicy(max_step=0.045)
    actions, end = _drive(policy, list(start))

    assert policy.complete
    assert all(abs(d) <= 0.045 for a in actions for d in a["delta_pos"])
    assert max(abs(end[i] - start[i]) for i in range(3)) <= policy.tol
    assert max(a["delta_pos"][2] for a in actions) > 0  # rises before moving sideways
    grippers = [a["gripper"] for a in actions]
    assert 1.0 in grippers and grippers[-1] == 0.0  # closes, then reopens


def test_motion_check_gripper_change_is_sent_even_when_already_in_place():
    policy = MotionCheckPolicy(max_step=0.05)
    actions, _ = _drive(policy, [0.0, 0.0, 0.0])
    last_close = max(i for i, a in enumerate(actions) if a["gripper"] == 1.0)
    reopen = actions[last_close + 1]  # same position as the close waypoint
    assert reopen["gripper"] == 0.0 and all(d == 0.0 for d in reopen["delta_pos"])


def test_motion_check_moves_on_when_a_workspace_limit_blocks_an_axis():
    policy = MotionCheckPolicy(max_step=0.05, max_acts_per_waypoint=4)
    actions, _ = _drive(policy, [0.0, 0.0, 0.0], stall_axis=2)
    assert policy.complete
    assert len(actions) <= 4 * len(MOTION_CHECK_WAYPOINTS)
