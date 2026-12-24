from types import SimpleNamespace

import numpy as np
import pytest

from environments.t701.backend import T701Backend
from environments.t701.pad_audit import assignments

pytestmark = pytest.mark.unit


def test_transient_contact_labels_reveal_only_the_robot_part():
    b = SimpleNamespace(_data=SimpleNamespace(contact=[]), _robot_geom_ids={1, 2},
                        _action_contacts=set(), _touching_map={1: "a_fingerA"})
    for a, c, dist in [(1, 9, .1), (8, 9, -.01), (9, 1, 0), (2, 8, -.01), (1, 2, 0)]:
        b._data.contact = [SimpleNamespace(geom1=a, geom2=c, dist=dist)]
        T701Backend._sample_contacts(b)
    b._data.contact = []
    T701Backend._sample_contacts(b)
    assert b._action_contacts == {"a_fingerA", "link", "self_contact"}


def test_limit_aware_tracking_is_local_t701_only():
    from environments.registry import ConfigError, load_episode

    with pytest.raises(ConfigError, match="T701"):
        load_episode("mock", "mock_pick_place", seed=1, limit_aware=True)


def test_tracking_clips_actuators_and_leaves_gripper_and_state_untouched():
    arm = SimpleNamespace(dof_adrs=[0, 1], qpos_adrs=[0, 1], act_ids=[0, 1])
    data = SimpleNamespace(qpos=np.zeros(2), qvel=np.zeros(2), ctrl=np.array([0., 0., .03]))
    model = SimpleNamespace(nv=2, opt=SimpleNamespace(timestep=.002), dof_damping=np.ones(2),
                            actuator_gainprm=np.ones((2, 1)),
                            actuator_ctrlrange=np.array([[-1., 1.], [-2., 2.]]))
    mj = SimpleNamespace(mj_mulM=lambda m, d, out, acc: np.copyto(out, acc))
    b = SimpleNamespace(_model=model, _data=data, _mj=mj, _arms={"arm": arm})
    T701Backend._track_reference(b, {"arm": np.array([.1, -.1])}, {"arm": np.zeros(2)})
    np.testing.assert_array_equal(data.ctrl, [1., -2., .03])
    np.testing.assert_array_equal(data.qpos, [0., 0.])
    np.testing.assert_array_equal(data.qvel, [0., 0.])


def test_pad_goal_is_independent_of_colors_and_instruction_text():
    assert assignments("exchange") == {0: 1, 1: 0}
    assert assignments("matching") == {0: 0, 1: 1}
    assert assignments("left:right") == {1: 0}
    assert assignments("right:left") == {0: 1}
    for invalid in ("", "left", "green:red", "right:both"):
        with pytest.raises(ValueError):
            assignments(invalid)
