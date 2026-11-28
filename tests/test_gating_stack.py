import math

import numpy as np
import pytest

from grain_vision.core import JOINTS, at_joint_target, estimate_loaded_bags, split_targets

TARGET = [-0.66, -1.62, 1.27, -1.22, -1.57, -2.23]


def check(positions, velocities=(0.0,) * 6, age=0.1, names=JOINTS):
    return at_joint_target(list(names), list(positions), list(velocities), TARGET,
                           received_at=10.0 - age, now=10.0, max_age=1.0)


def test_gating_accepts_stationary_pose_and_wraps_angles():
    assert check(TARGET)
    wrapped = list(TARGET)
    wrapped[5] += 2 * math.pi
    assert check(wrapped)


@pytest.mark.parametrize('case', ['offset', 'moving', 'stale', 'missing'])
def test_gating_rejects(case):
    positions, velocities, age, names = list(TARGET), [0.0] * 6, 0.1, list(JOINTS)
    if case == 'offset':
        positions[2] += 0.03
    elif case == 'moving':
        velocities[0] = 0.05
    elif case == 'stale':
        age = 1.5
    else:
        names[3] = 'other'
    assert not check(positions, velocities, age, names)


def test_split_targets():
    assert split_targets(TARGET * 2) == [TARGET, TARGET]
    with pytest.raises(ValueError):
        split_targets(TARGET[:5])


def grid_layer(nx, ny, cell=0.01):
    u, v = np.meshgrid((np.arange(nx) + 0.5) * cell, (np.arange(ny) + 0.5) * cell)
    return np.column_stack([u.ravel(), v.ravel()])


def test_stack_count_from_height_and_top_area():
    bag = (0.36, 0.24, 0.10)
    # Two full layers of five bags: top layer covers about 5 * 0.36 * 0.24 m^2.
    lower = grid_layer(72, 60)                    # 0.72 x 0.60 m
    top = grid_layer(72, 60) + [1.0, 0.0]          # shifted so cells don't merge
    uv = np.vstack([lower, top])
    heights = np.concatenate([np.full(len(lower), 0.09), np.full(len(top), 0.19)])
    loaded, layers, top_count = estimate_loaded_bags(uv, heights, bag, 5)
    assert (loaded, layers, top_count) == (10, 2, 5)
    assert estimate_loaded_bags(np.zeros((0, 2)), np.zeros(0), bag) == (0, 0, 0)
