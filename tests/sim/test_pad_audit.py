"""Disposable physics witnesses. No trajectories, coordinates or evaluator data enter agent prompts."""
import asyncio
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from control.pose import quat_angle_rad, quat_mul
from driver import adaptive, operations
from driver.grounding import Grounding
from driver.receipts import read
from environments.registry import load_episode
from environments.t701.pad_audit import PadAudit
from recording.events import EventEmitter
from session.session import Budgets, Session

pytestmark = pytest.mark.sim


class Witness:
    def __init__(self, spec, state=0, seed=1, task="t701_sort_pads"):
        self.backend = load_episode("t701", task, seed=seed, init_state_index=state,
                                    depth_images=False, limit_aware=True).backend
        assert self.backend.identity["joint_tracking"] == "limit_aware_v1"
        # Headless control still applies every command through the real Session.
        self.backend._render_rgb_frames = lambda *args: {}
        self.session = Session(self.backend, Budgets(40, 2000, 180, 24), EventEmitter())
        self.session.observe()
        self.audit = PadAudit(self.backend, spec)
        self.commands = []
        self.requests = []

    def hands(self):
        return np.array([a["ee_pos"] for a in self.session.last_observation.proprio["arms"].values()])

    def move(self, *goals):
        arms = {}
        for i, goal in enumerate(goals):
            action = {}
            if goal is not None:
                point, grip, *tilt = goal
                if tilt:
                    current = self.session.last_observation.proprio["arms"][f"robot{i}"]["ee_quat_wxyz"]
                    desired = [np.cos(tilt[0]/2), np.sin(tilt[0]/2), 0, 0]
                    rotation = quat_mul(desired, np.array(current)*[1, -1, -1, -1])
                    if quat_angle_rad(rotation) > .349:
                        axis = rotation[1:]/np.linalg.norm(rotation[1:])
                        rotation = np.r_[np.cos(.174), np.sin(.174)*axis]
                    action["delta_quat"] = rotation.tolist()
                if point is not None:
                    action["delta_pos"] = np.clip(np.array(point)-self.hands()[i], -.05, .05).tolist()
                action["gripper"] = float(grip)
            arms[f"robot{i}"] = action
        response = self.session.act({"arms": arms})
        assert response["outcome"] != "rejected", response
        self.commands.append(arms)

    def close(self):
        self.backend.close()


def _operate(w, arm, mode, delta):
    ground = Grounding(limits={a: {"max_delta_pos_m": [.05]*3, "max_delta_rot_rad": .349}
                               for a in w.session.last_observation.proprio["arms"]})

    def observe():
        obs = w.session.last_observation
        ground.snapshot(dict(step=obs.step, proprio=obs.proprio), {})
        return obs.proprio

    observe()
    state = adaptive.State(time.monotonic()+10, agent_led=True,
                           generation=ground.generation, frame=1)
    ctx = SimpleNamespace(grounding=ground, adaptive=state, actions=w.session.last_observation.step,
                          recovery=SimpleNamespace(remaining=6))

    async def act(ctx, args, phase):
        assert phase == mode
        result = w.session.act(args)
        return dict(outcome=result["outcome"], proprio=observe()), False

    args = dict(frame=1, mode=mode, arm=arm, delta=delta, max_actions=6)
    result, _ = asyncio.run(operations.operate(ctx, args, act))
    return result


@pytest.mark.parametrize("mode,delta", [
    ("push", [.03, 0, 0]), ("pull", [-.03, 0, 0]), ("rotate", [0, 0, .2]),
])
def test_loaded_local_operation(mode, delta):
    """Measure the payload independently from wrist travel after a known grasp."""
    record, = read(Path("docs/evidence/86/side/audit.json"))
    w = Witness("left:left", 25)
    try:
        for move in record["commands"][:12]:
            assert w.session.act({"arms": move})["outcome"] != "rejected"
        geom = w.audit.pairs[1][0]
        data = w.backend._data
        assert w.audit.held(geom)
        before = data.geom_xpos[geom].copy()
        rotation = data.geom_xmat[geom].reshape(3, 3).copy()
        result = _operate(w, "robot1", mode, delta)
        assert result["contact_history_complete"] and w.audit.held(geom), result
        if mode == "rotate":
            relative = data.geom_xmat[geom].reshape(3, 3) @ rotation.T
            assert np.arctan2(relative[1, 0], relative[0, 0]) > .1, result
        else:
            travel = data.geom_xpos[geom] - before
            assert travel[0] * np.sign(delta[0]) > .015, (travel, result)
            assert np.linalg.norm(travel - result["travel_m"]) < .005
    finally:
        w.close()


@pytest.mark.parametrize("index,name,goal", [(0, "transfer", "right:right"), (1, "side", "left:left")])
@pytest.mark.parametrize("yaw,friction", [(0, 1.8), (.12, 1.8), (0, 2.2), (-.12, 2.2)])
def test_matched_withdrawal(index, name, goal, yaw, friction):
    """Compare the original, a time-matched idle control and measured withdrawal."""
    record, = read(Path("docs/evidence/86") / name / "audit.json")
    commands = record["commands"]
    arm = f"robot{index}"
    starts, results, rises = [], [], []
    for method in ("original", "feedback", "idle"):
        w = Witness(goal, 24 + index)
        try:
            b = w.backend
            geom = w.audit.pairs[index][0]
            b._model.geom_friction[geom, 0] = friction
            if yaw:
                adr = (b._cube_r_qadr, b._cube_l_qadr)[index]
                b._data.qpos[adr+3:adr+7] = [np.cos(yaw/2), 0, 0, np.sin(yaw/2)]
            lifted = False
            for move in commands[:-3]:
                assert w.session.act({"arms": move})["outcome"] != "rejected"
                lifted |= w.audit.held(geom) and w.audit.centers()[index, 2] > .045
            assert lifted and not w.audit.held(geom)
            starts.append(b._data.qpos.copy())
            z = w.hands()[index, 2]
            if method == "feedback":
                result = _operate(w, arm, "withdraw", [0, 0, .09])
                assert result["stop"] == "hand settled", result
                assert 5 <= result["ticks"] <= 6
            else:
                for move in commands[-3:]:
                    assert w.session.act({"arms": move})["outcome"] != "rejected"
                if method == "idle":
                    for _ in range(result["ticks"] - 3):
                        w.move(None, None)
            rises.append(round(float(w.hands()[index, 2] - z), 6))
            results.append(w.audit.finish())
        finally:
            w.close()
    for start in starts[1:]:
        np.testing.assert_array_equal(starts[0], start)
    print(name, yaw, friction, [r["hold_steps"] for r in results], rises, result["ticks"])
    if not yaw and friction == 1.8:
        assert results[0]["hold_steps"] == (500, 38)[index]
    assert results[1]["passed"] and results[2]["passed"], results
    assert abs(rises[1] - .09) <= .004


@pytest.mark.parametrize("state", range(3))
def test_same_side_witness(state):
    w = Witness("right:right", state)
    try:
        x, y, _ = w.audit.initial[0]
        u, v, _ = w.backend._target_r
        for point, grip, steps in [
            ([x, y, .022], 0, 7), ([x, y, .022], 1, 3), ([x, y, .08], 1, 3),
            ([u, v, .08], 1, 4), ([u, v, .031], 1, 4), ([u, v, .031], 0, 2),
            ([u, v, .12], 0, 6),
        ]:
            for _ in range(steps):
                w.move((point, grip), None)
            if grip:
                assert w.audit.failure() == "hands_closed"
        assert len(w.commands) == 29
        assert w.audit.finish()["passed"]
    finally:
        w.close()


@pytest.mark.parametrize("state,mirror,seed,task", [
    *((i, mirror, 1, "t701_sort_pads") for i in range(3) for mirror in (False, True)),
    *((i, i == 13, 1, "t701_sort_pads") for i in range(12, 15)),
    (2, False, 2122636095, "t701_cue_transfer"),
])
def test_cross_workspace_witness(state, mirror, seed, task):
    """Physical upper bound only. Initial poses come from the test fixture."""
    w = Witness("left:right" if mirror else "right:left", state, seed, task)
    b = w.backend

    def run(p, g, q, h, n):
        for _ in range(n):
            right, left = (np.array(q)*[1,-1,1], np.array(p)*[1,-1,1]) if mirror else (p, q)
            w.move((right, h if mirror else g, .22 if abs(right[1]) < .1 else 0.),
                   (left, g if mirror else h, -.22 if abs(left[1]) < .1 else 0.))
            for arm in b._arms.values():
                low, high = b._model.actuator_ctrlrange[arm.act_ids].T
                assert np.all((low <= b._data.ctrl[arm.act_ids]) & (b._data.ctrl[arm.act_ids] <= high))

    try:
        x, y, _ = w.audit.initial[int(mirror)]
        u, v, _ = b._target_r if mirror else b._target_l
        if mirror:
            y, v = -y, -v
        park = [.23, .258, .11]
        run([x, y, .022], 0, park, 0, 4)
        run([x, y, .022], 1, park, 0, 2)
        run([x, y, .075], 1, park, 0, 2)
        run([.26, 0, .08], 1, park, 0, 5)
        run([.26, 0, .038], 1, park, 0, 2)
        run([.26, 0, .042], 0, park, 0, 2)
        home = [.23, -.26, .115]
        run([.26, -.04, .12], 0, park, 0, 2)
        run(home, 0, [.23, .19, .11], 0, 2)
        # Stay high while passing over the protected cube before the regrasp.
        run(home, 0, [.26, .085, .11], 0, 2)
        point = [.26, 0, .033]
        run(home, 0, [point[0], .01, .076], 0, 2)
        run(home, 0, point, 0, 3)
        run(home, 0, point, 1, 2)
        run(home, 0, [.26, .02, .088], 1, 2)
        run(home, 0, [u-.012, v, .045], 1, 4)
        run(home, 0, [u-.012, v, .036], 0, 1)
        run(home, 0, [u-.012, v, .12], 0, 3)
        assert len(w.commands) == 40
        result = w.audit.finish()
        assert result["passed"], result
    finally:
        w.close()


@pytest.mark.parametrize("state,seed,task", [
    *((i, 1, "t701_sort_pads") for i in (0, 1, 2, 15, 16, 17)), (2, 2122636095, "t701_cue_transfer"),
])
def test_exchange_witness(state, seed, task):
    exchange(Witness("exchange", state, seed, task))


def exchange(w):
    """No exchange primitive in the agent. Exercise both arms through the bounded interface."""

    def run(p, g, tilt, q, h, other_tilt, steps):
        def target(point, grip, angle):
            return dict(xyz=point, gripper=grip, quat_wxyz=[np.cos(angle/2), np.sin(angle/2), 0, 0])

        w.requests.append(dict(frame=1+len(w.requests), ticks=steps, targets={
            "robot0": target(p, g, tilt), "robot1": target(q, h, -other_tilt),
        }))
        for _ in range(steps):
            w.move((p, g, tilt), (q, h, -other_tilt))
            assert w.audit.violation is None

    try:
        (x, y, _), (u, v, _) = w.audit.initial
        left, right = w.backend._target_l, w.backend._target_r
        first = [left[0]-.01, left[1]-.015, .055]
        second = [max(.24, right[0]), right[1]+.013, .055]
        run([x,y,.022], 0, 0, [u,v,.022], 0, 0, 4)
        run([x,y,.022], 1, 0, [u,v,.022], 1, 0, 2)
        run([x,y,.08], 1, 0, [u,v,.08], 1, 0, 2)
        hold = [.135,.22,.10]
        run([.26,-.03,.085], 1, .23, hold, 1, 0, 4)
        run([.26,.03,.064], 1, .44, hold, 1, 0, 3)
        run(first, 1, .60, hold, 1, 0, 4)
        run(first, 0, .60, hold, 1, 0, 2)
        run([.26,.03,.11], 0, .44, [.12,.17,.09], 1, 0, 3)
        run([.29,-.08,.12], 0, .22, [.145,.105,.07], 1, .22, 3)
        park = [.31,-.26,.11]
        run([.31,-.135,.11], 0, 0, [.27,.025,.065], 1, .42, 3)
        run(park, 0, 0, second, 1, .60, 4)
        run(park, 0, 0, second, 0, .60, 2)
        run(park, 0, 0, [.29,-.025,.11], 0, .45, 4)
        assert len(w.commands) == 40
        result = w.audit.finish()
        assert result["passed"], result
    finally:
        w.close()


@pytest.mark.parametrize("batched", [False, True])
def test_record_and_replay_exchange(tmp_path, monkeypatch, batched):
    """Record a fresh rendered execution of the bounded commands and independently rescore it."""
    from test_adaptive_control import run_offline

    from driver.trajectory import replay_recording

    task, seed, state = "t701_cue_transfer", 2122636095, 2
    w = Witness("exchange", state, seed, task)
    exchange(w)
    root = tmp_path / "exchange"

    requests = []
    for index, request in enumerate(w.requests):
        # Keep the large post-release tracking errors at decision boundaries.
        if batched and index in (3, 5):
            continue
        frame = len(requests)+1
        if batched and index in (2, 4):
            segments = []
            for req in w.requests[index:index+2]:
                targets = {arm: {"xyz": goal["xyz"], "quat_wxyz": goal["quat_wxyz"]}
                           for arm, goal in req["targets"].items()}
                segments.append(dict(targets=targets, ticks=req["ticks"]))
            requests.append(("servo_path", dict(frame=frame, segments=segments)))
        else:
            requests.append(("servo_pose", dict(request, frame=frame)))

    def script(i, messages, tools):
        return requests[i]

    run, events, _ = run_offline(monkeypatch, root, "t701", task, state, script, seed=seed,
                                 turns=len(requests), policy="agent", limit_aware=True,
                                 instruction="Put each cube on the opposite color pad.")
    assert run["model_actions_used"] == 40, [e["stage"] for e in events if e["type"] == "adaptive_event"]
    report = replay_recording(root, probe_pads="exchange")
    assert report["config_match"] and report["matched"] and report["pads"]["passed"], report
    assert not report["recorded_success"]  # The original cue predicate is a different request.


def test_drift_during_hold(monkeypatch):
    w = Witness("right:right")
    b = w.backend
    try:
        place = b._cube_r_qadr
        b._data.qpos[place:place+3] = [*b._target_r[:2], .02295]
        apply = b._apply_ctrl_and_bias

        def perturb(joints, gaps):
            apply(joints, gaps)
            b._data.qpos[place] += .001

        monkeypatch.setattr(b, "_apply_ctrl_and_bias", perturb)
        result = w.audit.finish()
        assert result["reason"] == "unstable"
        assert 1 < result["hold_steps"] < result["required_steps"]
    finally:
        w.close()


def test_fixed_torso_contact_invalidates_exchange(monkeypatch):
    w = Witness("exchange", 2, 2122636095, "t701_cue_transfer")
    move = w.move

    def old_crossing(right, left):
        if 8 <= len(w.commands) < 15:
            point, grip, tilt = right
            right = ([.24, *point[1:]], grip, tilt)
        move(right, left)
        if w.audit.violation:
            assert "self_contact" in w.backend._action_contacts
            raise RuntimeError(w.audit.violation)

    monkeypatch.setattr(w, "move", old_crossing)
    with pytest.raises(RuntimeError, match="robot_collision"):
        exchange(w)


def test_pad_audit_negative_controls():
    w = Witness("right:left")
    b = w.backend
    try:
        cube, _, dof = b._pad_pairs[0]
        place = b._cube_r_qadr
        b._data.qpos[place:place+3] = [*b._target_r[:2], .02295]
        b._mj.mj_forward(b._model, b._data)
        w.audit.tick()
        assert w.audit.failure() == "missing_support"
        w.audit.goal = {0: 0}
        assert w.audit.failure() is None
        b._data.qvel[dof] = .15
        assert w.audit.failure() == "not_at_rest"
        b._data.qvel[dof] = 0
        b._data.qpos[place] += .03
        b._mj.mj_forward(b._model, b._data)
        w.audit.tick()
        assert w.audit.failure() == "overhang"
        b._data.qpos[b._cube_l_qadr] += .006
        b._mj.mj_forward(b._model, b._data)
        w.audit.tick()
        assert w.audit.failure() == "protected_cube"
        b._data.qpos[b._cube_l_qadr] -= .006
        b._mj.mj_forward(b._model, b._data)
        w.audit.tick()
        assert not w.audit.finish()["passed"]
    finally:
        w.close()


def test_withdrawal_servo_same_start():
    """Recreate the recorded v1 prefix to isolate motion 15 from the changed approach."""
    root = Path(__file__).resolve().parents[2]
    commands = read(root / "docs/evidence/111/transfer-0/audit.json")[0]["commands"]
    b = load_episode("t701", "t701_sort_pads", seed=1, init_state_index=30,
                     limit_aware=True, closed_loop=True).backend
    try:
        assert b.identity["joint_tracking"] == "limit_aware_v2"
        b._render_rgb_frames = lambda *args: {}
        session = Session(b, Budgets(40, 2000, 180, 24), EventEmitter())
        session.observe()
        b.closed_loop = False
        for cmd in commands[:-1]:
            session.act({"arms": cmd})
        b.closed_loop = True
        start = np.array(session.last_observation.proprio["arms"]["robot0"]["ee_pos"])
        np.testing.assert_allclose(start, [.208445, -.112918, .028441], atol=1e-5)
        reply = session.act({"arms": commands[-1]})
        delta = np.array(reply["arms"]["robot0"]["ee_pos"]) - start
        assert np.linalg.norm(delta - [0, 0, .05]) < .005
        assert reply["outcome"] == "completed" and session.model_actions_used == 15
        assert 300 < session.native_steps_used <= 340
    finally:
        b.close()


@pytest.mark.parametrize("budget", [27, 2000])
def test_bounded_servo_limits_and_contact(budget):
    root = Path(__file__).resolve().parents[2]
    commands = read(root / "docs/evidence/111/transfer-0/audit.json")[0]["commands"]
    b = load_episode("t701", "t701_sort_pads", seed=1, init_state_index=30,
                     limit_aware=True, closed_loop=True).backend
    try:
        b._render_rgb_frames = lambda *args: {}
        session = Session(b, Budgets(40, budget, 180, 24), EventEmitter())
        session.observe()
        first = session.act({"arms": commands[0]})
        assert session.model_actions_used == 1
        if budget == 27:
            assert first["step"] == 27 and first["outcome"] == "partial"
            assert session.act({"arms": commands[1]})["outcome"] == "rejected"
        else:
            assert first["outcome"] == "completed"
            second = session.act({"arms": commands[1]})
            assert second["outcome"] == "partial"
            assert second["observation"]["proprio"]["contact_parts_during_action"]
            assert second["step"] - first["step"] < 3*b.steps_per_action
    finally:
        b.close()


def test_servo_record_and_replay(tmp_path, monkeypatch):
    from test_adaptive_control import run_offline

    from driver.trajectory import replay_recording

    root = Path(__file__).resolve().parents[2]
    commands = read(root / "docs/evidence/111/transfer-0/audit.json")[0]["commands"]

    def script(i, messages, tools):
        return "act", {"arms": commands[i]}

    out = tmp_path / "servo"
    run, _, _ = run_offline(monkeypatch, out, "t701", "t701_sort_pads", 30, script,
                            seed=1, turns=2, policy="gear", model_name="gpt-6.1-sol",
                            limit_aware=True, depth_images=False)
    assert run["model_actions_used"] == 2
    assert read(out / "handshake.json")["identity"]["joint_tracking"] == "limit_aware_v2"
    report = replay_recording(out)
    assert report["matched"] and report["config_match"], report
