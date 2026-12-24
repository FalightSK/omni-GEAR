import asyncio
import time
from types import SimpleNamespace

import pytest

from driver import adaptive, agent, planning
from session.session import Session

pytestmark = pytest.mark.unit


def test_query_memory_is_bounded_and_invalidated_after_motion():
    state = adaptive.State(time.monotonic()+60, agent_led=True)
    ground = SimpleNamespace(generation=1)
    state.refresh(ground)
    for i in range(8):
        agent.remember_query(state, "a", [i, 0, 0], dict(reachable=None, position_error_m=.05))
    assert len(state.feasibility) == 6
    assert ("a", (0, 0, 0)) not in state.feasibility
    agent.remember_query(state, "a", [7, 0, 0], dict(reachable=True, position_error_m=0.0))
    assert len(state.feasibility) == 6
    assert state.feasibility["a", (7, 0, 0)]["reachable"]
    assert len(agent.recovery_context([{"role": "system", "content": "test"}], state)) == 2
    ground.generation += 1
    state.refresh(ground)
    assert not state.feasibility


def test_feasibility_discovery_is_optional():
    def names(keys):
        tools = agent.tools([{"function": {"name": k}} for k in keys], ["robot0"])
        return {t["function"]["name"] for t in tools}

    assert "check_reachability" not in names(["act", "read_depth"])
    assert "plan_motion" not in names(["act", "check_reachability"])
    assert {"plan_motion", "check_reachability"} <= names(["act", "check_reachability", "read_depth"])


def test_reachability_requires_observation_and_query_budget():
    backend = SimpleNamespace(control_profile=SimpleNamespace(arm_ids=("a",)),
                              check_reachability=lambda *_: dict(outcome="completed"))
    session = SimpleNamespace(backend=backend, active=True, last_observation=None,
                              _ik_remaining=1, deadline_monotonic=time.monotonic()+60)
    check = Session.check_reachability
    assert check(session, "a", [0]*3)["outcome"] == "observe_first"
    session.last_observation = SimpleNamespace(step=2)
    for arm, target in [("b", [0]*3), ("a", [0, 0, True]), ("a", [float("nan")]*3), ("a", [])]:
        assert check(session, arm, target)["outcome"] == "invalid_target_or_arm"
    assert check(session, "a", [0]*3) == dict(step=2, outcome="completed", queries_left=0)
    assert check(session, "a", [0]*3)["outcome"] == "query_limit"


def test_segment_does_not_certify_occlusion_or_hand_conflicts(monkeypatch):
    ground = SimpleNamespace(positions={"a": [0, 0, .1], "b": [.3, 0, .1]},
                             heights={"a": {"floor_z_world_m": 0}}, grip={"a": 0},
                             limits={"a": {"max_delta_pos_m": [.05]*3}, "b": {}})
    ctx = SimpleNamespace(grounding=ground, recovery=SimpleNamespace(remaining=10))
    ik = {"start_xyz": [0, 0, .1], "first_unconfirmed_xyz": None}

    def check(target):
        return asyncio.run(planning.segment(ctx, "a", target, ik, None))

    assert check([0, 0, -.02])["reason"] == "below floor"
    assert check([.24, 0, .1])["reason"] == "arm separation"

    async def survey(*args, **kwargs):
        return planning.Survey(None, 1, "occluded path")

    monkeypatch.setattr(planning, "survey", survey)
    assert check([.1, 0, .1]) == dict(min_actions=2, status="unknown", reason="occluded path")
