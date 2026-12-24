"""Physical evidence and the evaluator are separate."""
from types import SimpleNamespace

import pytest

from driver import coordinated
from driver.coordinated import Region
from driver.grounding import Grounding
from driver.monitor import Load, Monitor, location, supported

pytestmark = pytest.mark.unit


@pytest.fixture
def ctx():
    events = []
    ground = Grounding(limits={"a": {}}, positions={"a": [0.0, 0.0, 0.1]}, grip={"a": 0.6})
    return SimpleNamespace(log=events.append, events=events, direct_control=True, grounding=ground)


@pytest.mark.parametrize("case", ["valid", "held", "stale", "contact", "loaded", "motion",
                                  "unknown", "stall", "rotation", "closed", "post_contact", "no_step"])
def test_empty_hand_stationary_open(ctx, case):
    guard = Monitor(blocked="repeated motion stall" if case == "stall" else "slipped")
    ground = ctx.grounding
    ground.step = 7
    ground.contacts = [] if case != "unknown" else None
    ground.grip["a"] = .98
    ctx.holding_likely = case == "held"
    ctx.adaptive = SimpleNamespace(agent_led=True, generation=ground.generation, cancelled=False)
    ctx.last_act_observation = {"step": 7, "proprio": {"touching": [{}] if case == "contact" else []}}
    guard.mark(ctx, "a", "grip", "contradicted", reason="slipped")
    if case == "stale":
        ground.generation += 1
    if case == "loaded":
        guard.loads["a"] = object()
    cmd = {"gripper": 0}
    if case == "motion":
        cmd["delta_pos"] = [0, 0, .01]
    if case == "rotation":
        cmd["delta_quat"] = [1, 0, 0, 0]
    blocked = guard.before(ctx, None, {"a": cmd})
    if case not in {"valid", "closed", "post_contact", "no_step"}:
        assert blocked == guard.blocked and blocked
        return
    assert blocked is None and guard.blocked
    ground.step += int(case != "no_step")
    ground.contacts = ["finger"] if case == "post_contact" else []
    ground.grip["a"] = .9 if case == "closed" else .02
    guard.confirm_empty_reset(ctx, 7)
    assert (guard.blocked is None) == (case == "valid")


@pytest.fixture
def region():
    return Region("birdview", (20, 40, 40, 40), 43)


def test_support_tracking_disambiguates_from_duplicate_and_occlusion(region):
    moved = Region("birdview", (40, 40, 40, 40), 44)
    assert location(region, [region])[0] == "confirmed"
    assert location(region, [moved]) == ("contradicted", 0.5)
    assert location(region, [region, moved])[0] == "uncertain"
    assert location(region, [Region("birdview", (20, 40, 20, 40), 44)])[0] == "uncertain"


@pytest.mark.parametrize("state", ["confirmed", "uncertain", "contradicted"])
def test_support_needs_correct_height_and_whole_estimated_footprint(state):
    point = {"confirmed": [0, 0, 0.043], "contradicted": [0, 0.03, 0.043], "uncertain": None}[state]
    assert supported(point, [0, 0, 0.003], 0.04, 0.008, [0.025, 0.025]) == state
    assert supported([0, 0, 0.003], [0, 0, 0.003], 0.04, 0.008, [0.025, 0.025]) == "contradicted"


def test_terminal_contact_does_not_establish_release_or_stability(ctx):
    monitor = Monitor()
    monitor.terminal(ctx)
    assert all(e["state"] == "uncertain" for e in ctx.events)
    assert {e["effect"] for e in ctx.events} == {"release", "persistence"}


def test_release_needs_independent_observations(ctx):
    monitor = Monitor()
    args = (ctx, "a", [0, 0, 0.043], [0, 0, 0.003], 0.04, [0.02, 0.02])
    monitor.mark(ctx, "a", "release", "confirmed")
    for _ in range(2):
        monitor.settled(*args)
    assert monitor.latest["a", "persistence"].state == "uncertain"
    ctx.grounding.generation += 1
    monitor.settled(*args)
    assert monitor.latest["a", "persistence"].state == "confirmed"
    assert monitor.snapshot(4)["a"]["persistence"]["age"] == 3


@pytest.mark.parametrize("problem", ["gap", "slip", "vision"])
def test_expired_grip_or_slip_stops_before_next_move(monkeypatch, problem, ctx, region):
    monitor = Monitor(loads={"a": Load(region, region, 0.6, 0.04, {})})
    monitor.mark(ctx, "a", "grip", "confirmed")
    cmd = {"a": {"gripper": 1, "delta_pos": [0.02, 0, 0]}}
    assert not monitor.before(ctx, "transport", cmd)
    ctx.grounding.generation += 1
    if problem != "gap":
        monkeypatch.setattr(coordinated, "wrist_patch", lambda *_: region if problem == "slip" else None)
        if problem == "slip":
            ctx.grounding.grip["a"] = 0.98
        monitor.motion(ctx, "transport", cmd, False)
    assert monitor.before(ctx, "transport", cmd)
    assert sum(e["type"] == "safety_stop" for e in ctx.events) == 1


def test_stationary_lookalike_cannot_confirm_lift(ctx, region):
    monitor = Monitor(pending={"a": (region, region)})
    check = {"lift_m": 0.04, "wrist_match": False, "closure": 0.6, "surface_lift_m": 0}
    monitor.lifted(ctx, {"a": (region, region)}, {}, {"a": check}, False)
    assert monitor.blocked and not monitor.loads


def test_stall_requires_measured_lack_of_progress(ctx):
    guard = Monitor()
    for _ in range(3):
        guard.motion(ctx, "position", {"a": {"delta_pos": [0.02, 0, 0]}}, False)
    assert not guard.blocked
    guard.motion(ctx, "position", {"a": {"delta_pos": [0.02, 0, 0]}}, False)
    assert guard.blocked == "repeated motion stall"


def test_external_motion_uses_simulator_time_and_validates_layouts():
    from environments.backend import ConfigError
    from environments.t701.disturbance import PadMotion

    spec = {"first_step": 41, "last_step": 80, "offsets_xy_m": [[[0.04, 0], [0, 0]]]}
    origin = [[0.225, -0.105, 0.003], [0.27, 0.105, 0.003]]
    scenario = PadMotion.load(spec, 0, origin, 0.045)
    assert scenario.xy(40)[0, 0] == pytest.approx(0.225)
    assert scenario.xy(60)[0, 0] == pytest.approx(0.245)
    assert scenario.xy(80)[0, 0] == pytest.approx(0.265)
    assert scenario.xy(120)[0, 0] == pytest.approx(0.265)
    for change in ({"first_step": 99}, {"offsets_xy_m": [[[1, 0], [0, 0]]]},
                   {"offsets_xy_m": [[[0, 0.18], [0, -0.18]]]}):
        with pytest.raises(ConfigError):
            PadMotion.load({**spec, **change}, 0, origin, 0.045)


def test_stopped_hand_cannot_translate_sideways_in_manual_recovery(ctx):
    guard = Monitor(blocked="empty closure")
    ctx.adaptive = SimpleNamespace(cancelled=False, generation=0, manual=True)
    assert not guard.before(ctx, None, {"a": {"gripper": 0, "delta_pos": [0, 0, 0.01]}})
    assert guard.before(ctx, None, {"a": {"delta_pos": [0.02, 0, 0.01]}})
    ctx.adaptive.cancelled = True
    assert guard.before(ctx, None, {"a": {"gripper": 0}})


@pytest.mark.parametrize("side", [28, 52])
def test_tracking_rejects_a_different_footprint_even_if_both_spans_fit(region, side):
    other = Region("birdview", (90, 100, side, side), region.hue)
    assert location(region, [other]) == ("uncertain", None)
    assert location(region, [other, region]) == ("confirmed", 0.0)
    shifted = Region("birdview", (40, 40, 40, 40), region.hue)
    assert location(region, [other, shifted]) == ("contradicted", 0.5)
    # Small render differences are still plausible, so an actual duplicate blocks transport.
    near_size = Region("birdview", (90, 100, 36, 42), region.hue)
    assert location(region, [near_size, region]) == ("uncertain", None)
