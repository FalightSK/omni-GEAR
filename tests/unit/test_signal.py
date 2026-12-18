from types import SimpleNamespace

import numpy as np
import pytest

from environments.backend import ConfigError
from environments.t701.signal import Protection, Signal

pytestmark = pytest.mark.unit


def spec():
    return {"match": True, "center_xy": [0.30, 0], "radius_m": 0.024,
            "layouts": [[0, 0], [1, 0], [2, 1], [3, 1]]}


def test_cue_changes_with_layout_and_rule():
    assert [Signal.load(spec(), i).active for i in range(4)] == [0, 1, 1, 0]
    for i in range(4):
        regular = Signal.load(spec(), i)
        inverse = Signal.load(dict(spec(), match=False), i)
        assert regular.cue == inverse.cue and regular.active != inverse.active
    regular.check_clearance([[0.25, 0.15, 0.003]], 0.045)
    with pytest.raises(ConfigError):
        regular.check_clearance([[0.27, 0.01, 0.003]], 0.045)
    with pytest.raises(ConfigError):
        Signal.load(spec(), 4)


@pytest.mark.parametrize("change", [
    {"match": 1}, {"center_xy": [0.06, 0]}, {"center_xy": [0.1, float("nan")]},
    {"radius_m": -0.01}, {"layouts": [[False, 0]]}, {"layouts": [[0, 2]]},
    {"layouts": [[1]]}, {"layouts": None},
])
def test_invalid_cue(change):
    with pytest.raises(ConfigError):
        Signal.load({**spec(), **change}, 0)


@pytest.mark.parametrize("fail", ["contact", "shift"])
def test_protected_object_violation_survives_restoration(fail):
    guard = Protection(0, np.zeros(3))
    data = SimpleNamespace(geom_xpos=np.zeros((1, 3)), contact=[])
    robot = {4, 5}
    # Contact with the table does not count as arm contact.
    data.contact = [SimpleNamespace(geom1=0, geom2=1, dist=-0.0001)]
    guard.update(data, robot, 3)
    assert guard.clear(data, robot) and guard.violation is None
    if fail == "shift":
        data.geom_xpos[0, 0] = 0.006
    else:
        data.contact = [SimpleNamespace(geom1=5, geom2=0, dist=0.0)]
    assert not guard.clear(data, robot)
    guard.update(data, robot, 4)
    guard.update(data, robot, 5)
    data.geom_xpos[:] = 0
    data.contact.clear()
    guard.update(data, robot, 6)
    assert guard.clear(data, robot) and guard.report()["first_violation_step"] == 4
    assert guard.contact is (fail == "contact")
