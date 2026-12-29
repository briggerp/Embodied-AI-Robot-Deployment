import numpy as np
import pytest
from arm_acceptance.motion import HOME, MOTIONS, joint_motion

LOW = [-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973]
HIGH = [2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973]


@pytest.mark.parametrize("name", MOTIONS)
def test_starts_and_ends_at_rest_at_home(name):
    _, position, velocity, _ = joint_motion(name)
    for row in (0, -1):
        assert position[row] == pytest.approx(HOME)
        assert velocity[row] == pytest.approx(0, abs=1e-4)


@pytest.mark.parametrize("name", MOTIONS)
def test_stays_within_limits(name):
    _, position, velocity, _ = joint_motion(name)
    assert (position > np.add(LOW, 0.1)).all()
    assert (position < np.subtract(HIGH, 0.1)).all()
    assert np.abs(velocity).max() < 2.0


def test_every_joint_moves():
    for name in MOTIONS:
        assert (np.ptp(joint_motion(name)[1], axis=0) > 0.3).all()
