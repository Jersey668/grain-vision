import math

import numpy as np

from grain_vision.core import BagParams, detect_bags
from grain_vision.core.geometry import angle_distance, depth_to_points, transform_points
from grain_vision.core.synthetic import Intrinsics, bag, look_down_camera, render_depth

# Numbers from the team's eight_layers_fast.yaml (view 0).
TRUCK_TOP = 0.10
BAG = (0.36, 0.24, 0.10)
VIEW_C, VIEW_H = (0.38, 0.58), (0.57, 0.26)
PARAMS = BagParams(size=BAG, truck_top=TRUCK_TOP)


def observe(boxes, cam_z=1.2, noise=0.001, seed=0):
    cam = look_down_camera((VIEW_C[0], VIEW_C[1], cam_z), yaw=0.0)
    depth = render_depth(boxes, TRUCK_TOP, (-0.8, 1.6, -0.1, 1.3), cam, noise=noise, seed=seed)
    return transform_points(cam, depth_to_points(depth, *Intrinsics().values, stride=1))


def nearest(detections, xy):
    return min(detections, key=lambda d: math.dist(d.center[:2], xy))


def yaw_error(a, b):
    return min(angle_distance(a, b), angle_distance(a, b + math.pi))


def test_neat_grid_all_candidates():
    truth = [bag((VIEW_C[0] + dx, VIEW_C[1] + dy), 0.0, BAG, TRUCK_TOP)
             for dx in (-0.365, 0.0, 0.365) for dy in (-0.1225, 0.1225)]
    scene = detect_bags(observe(truth), PARAMS, VIEW_C, VIEW_H)
    cands = scene.candidates
    assert len(cands) == 6, [(d.reason, d.size) for d in scene.detections]
    for box in truth:
        d = nearest(cands, box.center_xy)
        assert math.dist(d.center[:2], box.center_xy) < 0.015
        assert abs(d.center[2] - (TRUCK_TOP + BAG[2] / 2)) < 0.02
        assert yaw_error(d.yaw, box.yaw) < math.radians(3)
        assert abs(d.size[0] - BAG[0]) < 0.04 and abs(d.size[1] - BAG[1]) < 0.04
        assert d.tilt < math.radians(3)
        assert d.confidence >= 0.8
    assert len(scene.obstacle_points) > 100


def test_random_pile_only_exposed_bags_are_candidates():
    a = bag((0.10, 0.58), 0.0, BAG, TRUCK_TOP)
    b = bag((0.47, 0.58), 0.0, BAG, TRUCK_TOP)
    c = bag((0.285, 0.58), 0.15, BAG, TRUCK_TOP + BAG[2])                 # lies across a and b
    d = bag((0.82, 0.58), math.pi / 2, BAG, TRUCK_TOP, tilt=(math.radians(10), 0.0))
    e = bag((0.10, 0.84), 0.0, BAG, TRUCK_TOP)                            # half outside the view
    scene = detect_bags(observe([a, b, c, d, e]), PARAMS, VIEW_C, VIEW_H)
    cands = scene.candidates
    found = {name: any(math.dist(x.center[:2], box.center_xy) < 0.05 for x in cands)
             for name, box in zip('abcde', (a, b, c, d, e))}
    assert found == {'a': False, 'b': False, 'c': True, 'd': True, 'e': False}, \
        [(x.reason, x.center) for x in scene.detections]
    top = nearest(cands, c.center_xy)
    assert yaw_error(top.yaw, 0.15) < math.radians(3)
    assert abs(top.center[2] - (TRUCK_TOP + 1.5 * BAG[2])) < 0.02
    tilted = nearest(cands, d.center_xy)
    assert abs(tilted.tilt - math.radians(10)) < math.radians(2)
    assert yaw_error(tilted.yaw, math.pi / 2) < math.radians(3)


def test_merged_bags_are_not_offered():
    flat = [bag((0.20, 0.58), 0.0, BAG, TRUCK_TOP, dome=0.0),
            bag((0.56, 0.58), 0.0, BAG, TRUCK_TOP, dome=0.0)]
    scene = detect_bags(observe(flat), PARAMS, VIEW_C, VIEW_H)
    assert scene.candidates == []
    assert any('合并' in d.reason for d in scene.detections)


def test_narrow_substitute_bags():
    small = (0.30, 0.18, 0.08)          # e.g. a sand-filled woven bag used as a stand-in
    params = BagParams(size=small, truck_top=TRUCK_TOP)
    truth = [bag((VIEW_C[0] + dx, VIEW_C[1] + dy), 0.0, small, TRUCK_TOP, dome=0.025)
             for dx in (-0.305, 0.0, 0.305) for dy in (-0.0925, 0.0925)]
    cands = detect_bags(observe(truth), params, VIEW_C, VIEW_H).candidates
    assert len(cands) == 6
    for box in truth:
        assert math.dist(nearest(cands, box.center_xy).center[:2], box.center_xy) < 0.015


def test_empty_view():
    scene = detect_bags(observe([]), PARAMS, VIEW_C, VIEW_H)
    assert scene.detections == [] and len(scene.obstacle_points) == 0


def test_repeatable_under_noise():
    truth = [bag((0.20, 0.58), 0.2, BAG, TRUCK_TOP), bag((0.62, 0.55), -0.3, BAG, TRUCK_TOP)]
    centres = []
    for seed in range(3):
        cands = detect_bags(observe(truth, noise=0.002, seed=seed), PARAMS, VIEW_C, VIEW_H).candidates
        assert len(cands) == 2
        centres.append(np.array(nearest(cands, truth[0].center_xy).center))
    assert np.max(np.ptp(np.array(centres), axis=0)) < 0.01
