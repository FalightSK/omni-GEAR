"""Independent spring and single-arm calibration fixtures. No benchmark layout or sequence."""
import asyncio
from types import SimpleNamespace as NS

import pytest
import yaml

from driver import contact_view, stroke
from driver.adaptive import State
from driver.grounding import Grounding
from driver.llm_agent import _public_feedback
from environments.registry import DEFAULT_CONFIG_ROOT, _build_t701
from environments.t701.buttons import Buttons, SwitchJudge
from recording.events import EventEmitter
from recording.frames import frames_to_png
from session.session import Budgets, Session

pytestmark = pytest.mark.sim


def test_spring_fixture_responds_only_to_contact_and_unloads():
    mj = pytest.importorskip("mujoco")
    if not hasattr(mj, "MjSpec"):
        pytest.skip("requires the T701 simulator environment")
    buttons = Buttons(((0.20, -0.1, 0.075), (0.20, 0.1, 0.075)), ("blue", "red"))
    spec = mj.MjSpec()
    buttons.build(spec.worldbody, mj)
    tip = spec.worldbody.add_body()
    tip.mocap = True
    tip.pos = [0.20, 0.1, 0.10]
    g = tip.add_geom()
    g.name = "probe"
    g.type = mj.mjtGeom.mjGEOM_SPHERE
    g.size = [0.01, 0, 0]
    model = spec.compile()
    data = mj.MjData(model)
    finger = model.geom("probe").id
    judge = SwitchJudge(model, buttons, {finger}, {finger})

    def advance(y, z, n):
        data.mocap_pos[0] = [0.20, y, z]
        for _ in range(n):
            mj.mj_step(model, data)
            judge.tick(data, round(data.time / model.opt.timestep))

    advance(0.1, 0.10, 100)
    assert not judge.events and not judge.violation
    for y in (0.1, -0.1):
        for i in range(25):
            advance(y, 0.10 - 0.001 * i, 3)
        advance(y, 0.076, 50)
        assert judge.pressed and not judge.complete
        advance(y, 0.10, 150)
    assert judge.complete
    assert all(0.006 < stroke < 0.015 for stroke in judge.peak.values())


@pytest.mark.parametrize("arm,z", [("robot0", 0.039), ("robot1", 0.065)])
def test_one_hand_on_calibration_plunger(arm, z):
    mj = pytest.importorskip("mujoco")
    if not hasattr(mj, "MjSpec"):
        pytest.skip("requires the T701 simulator environment")
    # The unused control is off to one side. The evaluator alone reads joint state.
    layout = {"red": [0.233, -0.204 if arm == "robot0" else 0.204, z],
              "blue": [0.37, 0, 0.046], "first": "red"}
    env = yaml.safe_load((DEFAULT_CONFIG_ROOT / "environments/t701.yaml").read_bytes())
    bundle = _build_t701(env, {"buttons": {"layouts": [layout]}, "description": "Press once."}, 0)
    session = Session(bundle.backend, Budgets(22, 800, 120, 8), EventEmitter(), renderer=frames_to_png)
    records = []
    ground = Grounding(limits=session.handshake_payload()["control_profile"]["arms"])
    ctx = NS(grounding=ground, adaptive=State(float("inf")), direct_control=False, holding_likely=False,
             recovery=NS(remaining=22, depth_left=8), log=records.append)

    async def sample(ctx, camera, patch):
        return _public_feedback(session.read_depth(camera, patch))

    async def act(ctx, args, *, phase):
        feedback = _public_feedback(session.act(args))
        obs = feedback["observation"]
        ground.snapshot(obs, obs["cameras_b64"], moved=True)
        return {"proprio": obs["proprio"]}, feedback.get("episode_ended")

    try:
        obs = _public_feedback(session.observe())
        ground.snapshot(obs, obs["cameras_b64"])
        ctx.adaptive.refresh(ground)
        assert contact_view.offer(ctx, "Press once.", {}, [])
        label = next(k for k, v in ctx.adaptive.contacts.items() if v.camera == arm + "_eye_in_hand")
        args = {"frame": ctx.adaptive.frame, "order": [label]}
        _, done = asyncio.run(stroke.execute(ctx, "press", args, act, sample))
        assert not done and session.model_actions_used <= 20
        trace = bundle.backend.result()["scene_gt"]["switches"]
        assert not trace["violation"]
        assert [e.get("pressed", e.get("released")) for e in trace["events"]] == ["red", "red"], trace
        assert records[-1]["touches"] == 0
    finally:
        bundle.backend.close()
