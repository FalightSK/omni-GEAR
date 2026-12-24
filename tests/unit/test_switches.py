"""Negative controls for the spring-switch evaluator."""
from types import SimpleNamespace as NS

import pytest

from environments.backend import ConfigError
from environments.t701.buttons import Buttons, SwitchJudge

pytestmark = pytest.mark.unit


def fixture():
    return {"layouts": [{"blue": [0.18, -0.14, 0.07], "red": [0.20, 0.1, 0.05], "first": "blue"}]}


@pytest.mark.parametrize("change", [{"red": [0.18, -0.14, 0.06]}, {"blue": [0.0, 0.0, 0.04]},
                                    {"first": "green"}, {"blue": [0.25, 0.16, float("nan")]}])
def test_bad_layout(change):
    cfg = fixture()
    cfg["layouts"][0].update(change)
    with pytest.raises(ConfigError):
        Buttons.load(cfg, 0)


@pytest.fixture
def judge():
    def lookup(name):
        return NS(id=int(name[7]))
    model = NS(geom=lookup, joint=lookup, jnt_qposadr=[0, 1], opt=NS(timestep=0.002))
    return SwitchJudge(model, Buttons.load(fixture(), 0), {10, 11}, {10, 11, 12})


def tick(judge, n, caps=(), depth=0.009, part=10, dist=-0.0001):
    data = NS(qpos=[depth if i in caps else 0 for i in (0, 1)],
              contact=[NS(geom1=part, geom2=i, dist=dist) for i in caps])
    for step in range(n):
        judge.tick(data, step)


def test_requires_both_dwell_and_passive_return(judge):
    tick(judge, 29, [1])
    tick(judge, 50)
    tick(judge, 50, [1], 0.005)
    tick(judge, 50, [1], dist=0.0001)
    tick(judge, 50)
    assert not judge.events
    tick(judge, 30, [1])
    tick(judge, 24)
    assert judge.pressed and not judge.released
    tick(judge, 1)
    assert judge.released == ["blue"]
    tick(judge, 50, [0])
    assert not judge.complete
    tick(judge, 25)
    assert judge.complete and judge.released == ["blue", "red"]
    assert len(judge.report()["events"]) == 4
    tick(judge, 1, [1])
    assert not judge.complete


@pytest.mark.parametrize(("caps", "part"), [([0], 10), ([1, 0], 11), ([1], 12)])
def test_one_wrong_substep_latches_failure(judge, caps, part):
    tick(judge, 1, caps, part=part)
    for cap in (1, 0):
        tick(judge, 50, [cap])
        tick(judge, 50)
    assert judge.violation and not judge.complete


def test_premature_second_touch_fails(judge):
    tick(judge, 40, [1])
    tick(judge, 20)
    tick(judge, 1, [0])
    assert judge.violation and not judge.complete
