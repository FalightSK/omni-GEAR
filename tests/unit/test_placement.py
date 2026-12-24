"""Independent outcome checks must not credit help supplied by a replay."""

from copy import deepcopy

import pytest

from driver.placement import _released, _retreat, assess, retained

pytestmark = pytest.mark.unit


def test_payload_diameter_includes_separated_parts_and_self_pairs():
    from environments.workspace_audit import diameter

    assert diameter([((0, 0, 0), .04)]) == pytest.approx(.08)
    assert diameter([((0, 0, 0), .02), ((0, .1, 0), .03)]) == pytest.approx(.15)


def test_world_mounted_robot_does_not_hide_table():
    from environments.workspace_audit import scene_ids

    assert scene_ids([0, 0, 1, 1, 2], {0, 2}) == [1, 4]


def test_lift_margin_includes_rotation_and_uncertainty():
    from environments.workspace_audit import lift_margin

    assert lift_margin(.1, .05, .06, 0, .01, .005, .003, .005) == pytest.approx(.027)
    assert lift_margin(.1, .05, .06, 60, .01, .005, .003, .005) == pytest.approx(-.033)
    with pytest.raises(ValueError):
        lift_margin(.1, .05, .06, 0, .01, .005, .003, 0)


def test_rotated_box_vertical_bound():
    from environments.workspace_audit import box_support

    assert box_support([0, 0, -1], [.5, .2, .02]) == pytest.approx(.02)
    assert box_support([-.6, .8, 0], [.5, .2, .02]) == pytest.approx(.46)


@pytest.fixture
def placement():
    sample = {
        "phase": "hold", "seconds": 0, "goal": True, "max_closure": 0.0, "min_rise_m": 0.06,
        "bodies": {"item": {"xyz": [0, 0, 0], "quat": [1, 0, 0, 0],
                            "robot_contact": False, "supports": ["tray"]}},
    }
    return [dict(deepcopy(sample), phase=phase, seconds=i/2)
            for i, phase in enumerate(["terminal", "open", "withdraw", "hold", "hold", "hold"])]


def test_released_hands_must_have_opened_before_evaluation():
    events = []
    for a, b in [(1, 1), (0, None), (None, None), (None, 0), (None, None), (0.5, None)]:
        action = {"a": {"gripper": a}, "b": {"gripper": b}}
        events.append({"type": "act_accepted", "payload": {"action": action}})
    assert [_released(events[:i], ("a", "b")) for i in range(1, 7)] == [
        False, False, False, True, True, False,
    ]


def test_stable_placement_requires_policy_release(placement):
    assert assess(placement, True)["passed"]
    assert not assess(placement, False)["passed"]
    assert not assess(placement[:-1], True)["passed"]
    placement[0]["max_closure"] = 0.8
    assert not assess(placement, True)["passed"]


@pytest.mark.parametrize("key,value", [
    ("xyz", [0.011, 0, 0]), ("quat", [0, 1, 0, 0]), ("supports", []),
    ("supports", ["table"]), ("robot_contact", True),
])
def test_dropped_rotated_or_propped_placement(placement, key, value):
    placement[-2]["bodies"]["item"][key] = value
    assert not assess(placement, True)["passed"]


def test_transient_loss_or_incomplete_withdrawal(placement):
    placement[1]["goal"] = False
    assert not assess(placement, True)["passed"]
    placement[1]["goal"] = True
    placement[-1]["min_rise_m"] = 0.01
    assert not assess(placement, True)["passed"]


def test_withdrawal_feedback_only_raises_lagging_hand_and_never_restarts_after_hold():
    origin = {"a": 0.1, "b": 0.2}
    current = {"a": {"ee_pos": [0, 0, 0.17]}, "b": {"ee_pos": [0, 0, 0.235]}}
    assert _retreat(4, current, origin, False) == pytest.approx({"a": 0, "b": 0.025})
    assert not _retreat(4, current, origin, True)
    assert not _retreat(8, current, origin, False)
    current["b"]["ee_pos"][2] = 0.256
    assert not _retreat(4, current, origin, False)


@pytest.mark.parametrize("index,change", [
    (0, {"travel_m": 0.01}), (2, {"travel_m": -0.11}), (1, {"goal": False}),
    (1, {"contact": True}), (2, {"retreat_m": 0.04}), (2, {"seconds": 1.1}),
])
def test_sliding_fixture_must_stay_closed_without_hand_pressure(index, change):
    samples = [dict(phase="terminal" if i == 0 else "hold", seconds=t, travel_m=-0.12,
                    retreat_m=0.06 if i else 0, contact=i == 0, goal=True)
               for i, t in enumerate((0, 0.2, 1.21))]
    assert retained(samples)["passed"]
    samples[index].update(change)
    assert not retained(samples)["passed"]
