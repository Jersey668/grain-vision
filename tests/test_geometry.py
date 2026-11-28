import math

import numpy as np

from grain_vision.core import geometry as g
from grain_vision.core.io import load_frame, save_frame


def test_quaternion_round_trip():
    rot = g.rpy_matrix(0.2, -0.4, 1.3)
    q = g.quat_from_matrix(rot)
    assert abs(sum(v * v for v in q) - 1) < 1e-12
    assert np.allclose(g.matrix_from_quat(q), rot, atol=1e-12)
    assert abs(g.yaw_of_quat(g.quat_from_yaw(0.7)) - 0.7) < 1e-12


def test_depth_to_points_and_transform():
    depth = np.zeros((4, 6), np.float32)
    depth[2, 3] = 2.0
    pts = g.depth_to_points(depth, 100.0, 100.0, 3.0, 2.0)
    assert np.allclose(pts, [[0.0, 0.0, 2.0]])
    t = g.transform_from_xyz_rpy((1.0, 2.0, 3.0), (0.0, 0.0, math.pi / 2))
    assert np.allclose(g.transform_points(t, [[1.0, 0.0, 0.0]]), [[1.0, 3.0, 3.0]])


def test_oriented_rect_recovers_rotated_rectangle():
    corners = g.rect_corners((0.3, -0.2), 0.4, 0.36, 0.24)
    xs = np.linspace(0, 1, 40)
    pts = np.array([corners[0] + a * (corners[1] - corners[0]) + b * (corners[3] - corners[0])
                    for a in xs for b in xs])
    centre, length, width, yaw = g.oriented_rect(pts)
    assert np.allclose(centre, (0.3, -0.2), atol=1e-3)
    assert abs(length - 0.36) < 2e-3 and abs(width - 0.24) < 2e-3
    assert g.angle_distance(yaw, 0.4) < 1e-3 or g.angle_distance(yaw, 0.4 + math.pi) < 1e-3


def test_ransac_plane_ignores_outliers():
    rng = np.random.default_rng(1)
    xy = rng.uniform(-1, 1, (500, 2))
    z = 0.1 * xy[:, 0] + 0.5 + rng.normal(0, 0.001, 500)
    pts = np.column_stack([xy, z])
    pts[:50, 2] += 0.3
    centroid, normal, mask = g.ransac_plane(pts, 0.01)
    assert mask[50:].mean() > 0.98 and not mask[:50].any()
    assert abs(g.tilt_of_normal(normal) - math.atan(0.1)) < 2e-3


def test_median_depth_ignores_missing():
    a = np.array([[1.0, 0.0]], np.float32)
    b = np.array([[1.2, 0.0]], np.float32)
    c = np.array([[1.1, 2.0]], np.float32)
    out = g.median_depth([a, b, c])
    assert abs(out[0, 0] - 1.1) < 1e-6 and abs(out[0, 1] - 2.0) < 1e-6


def test_rotation_aligning_up():
    up_cam = np.array([0.0, -0.8, -0.6])          # camera pitched down
    rot = g.rotation_aligning_up(up_cam)
    assert np.allclose(rot @ up_cam, [0, 0, 1])
    assert np.allclose(rot @ rot.T, np.eye(3), atol=1e-12)


def test_frame_round_trip(tmp_path):
    depth = np.ones((3, 4), np.float32)
    path = save_frame(tmp_path / 'f.npz', depth, (1, 2, 3, 4), T_base_cam=np.eye(4), meta={'名称': 'x'})
    data = load_frame(path)
    assert data['fx'] == 1 and data['cy'] == 4 and data['meta']['名称'] == 'x'
    assert np.allclose(data['T_base_cam'], np.eye(4)) and data['accel'] is None
