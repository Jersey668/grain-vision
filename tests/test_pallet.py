import math

import numpy as np

from grain_vision.core import PalletParams, PalletTracker, measure_pallet
from grain_vision.core.geometry import angle_distance, depth_to_points, transform_points
from grain_vision.core.synthetic import Intrinsics, layer_on_pallet, look_down_camera, pallet, render_depth

# Numbers from the team's eight_layers_fast.yaml / sim defaults.
GROUND, HEIGHT, SIZE = -1.05, 0.12, (0.78, 0.78)
CENTER, YAW = (0.42, -0.52), 0.06
BAG = (0.36, 0.24, 0.10)
TOP = GROUND + HEIGHT
PARAMS = PalletParams(size=SIZE, height=HEIGHT, ground_z=GROUND, zone_center=(0.45, -0.55),
                      zone_size=(1.10, 1.10), bag_size=BAG)


def observe(boxes, noise=0.001, seed=0):
    cam = look_down_camera((0.42, -0.52, TOP + 1.1), yaw=0.3)
    depth = render_depth(boxes, GROUND, (-0.7, 1.5, -1.7, 0.6), cam, noise=noise, seed=seed)
    return transform_points(cam, depth_to_points(depth, *Intrinsics().values, stride=2))


def empty_pallet(size=SIZE):
    return pallet(CENTER, YAW, size, HEIGHT, GROUND)


def test_empty_pallet_pose():
    m = measure_pallet(observe(empty_pallet()), PARAMS)
    assert m.found, m.message
    assert math.dist(m.position[:2], CENTER) < 0.01
    assert abs(m.position[2] - TOP) < 0.005
    assert angle_distance(m.yaw, YAW) < 0.01
    assert m.tilt < 0.01
    assert m.loaded_bags == 0 and m.load_area <= PARAMS.empty_max_area
    assert m.confidence > 0.8


def test_one_and_two_layers_are_counted():
    one = empty_pallet() + layer_on_pallet(CENTER, YAW, TOP, BAG, 0)
    m1 = measure_pallet(observe(one), PARAMS)
    assert m1.found, m1.message
    assert (m1.loaded_bags, m1.layers) == (5, 1)
    two = one + layer_on_pallet(CENTER, YAW, TOP, BAG, 1)
    m2 = measure_pallet(observe(two), PARAMS)
    assert m2.found, m2.message
    assert (m2.loaded_bags, m2.layers) == (10, 2)
    # Pose still comes from the pallet outline, not from the bags.
    assert math.dist(m2.position[:2], CENTER) < 0.015
    assert angle_distance(m2.yaw, YAW) < 0.02


def test_no_pallet():
    m = measure_pallet(observe([]), PARAMS)
    assert not m.found and '没有托盘' in m.message


def test_wrong_size_is_rejected():
    m = measure_pallet(observe(empty_pallet((0.60, 0.60))), PARAMS)
    assert not m.found and '尺寸' in m.message


def test_square_pallet_yaw_follows_reference():
    m = measure_pallet(observe(pallet(CENTER, YAW + math.pi / 2, SIZE, HEIGHT, GROUND)), PARAMS,
                       reference_yaw=0.0)
    # A square pallet turned by 90 degrees looks identical; keep the yaw near the reference.
    assert angle_distance(m.yaw, YAW) < 0.01


def test_tracker_ids():
    tracker = PalletTracker(miss_limit=2)
    a = tracker.update((0.4, -0.5, -0.9), 0.06)
    assert tracker.update((0.401, -0.5, -0.9), 0.061) == a
    b = tracker.update((0.7, -0.5, -0.9), 0.06)
    assert b != a
    assert not tracker.miss() and tracker.miss()
    assert tracker.update((0.7, -0.5, -0.9), 0.06) != b


def test_measurement_is_repeatable_under_noise():
    yaws = [measure_pallet(observe(empty_pallet(), seed=s), PARAMS).yaw for s in range(3)]
    assert np.ptp(yaws) < 0.01
