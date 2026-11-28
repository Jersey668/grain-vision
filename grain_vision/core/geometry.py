"""Pure numpy geometry helpers. No ROS imports (see AGENTS.md).

Conventions: metres, radians, quaternions in ROS order (x, y, z, w),
4x4 homogeneous transforms ``T_a_b`` map points from frame b into frame a.
"""
from __future__ import annotations

import math
import warnings
from dataclasses import dataclass

import cv2
import numpy as np


# --------------------------------------------------------------------------- angles

def wrap_angle(angle: float) -> float:
    """Wrap to [-pi, pi]."""
    return math.remainder(angle, 2.0 * math.pi)


def angle_distance(a: float, b: float) -> float:
    return abs(wrap_angle(a - b))


# ---------------------------------------------------------------------- rotations

def quat_from_matrix(rotation) -> tuple[float, float, float, float]:
    """Rotation matrix -> unit quaternion (x, y, z, w) with w >= 0."""
    m = np.asarray(rotation, dtype=float)
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w, x = 0.25 * s, (m[2, 1] - m[1, 2]) / s
        y, z = (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w, x = (m[2, 1] - m[1, 2]) / s, 0.25 * s
        y, z = (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w, x = (m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s
        y, z = 0.25 * s, (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w, x = (m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s
        y, z = (m[1, 2] + m[2, 1]) / s, 0.25 * s
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    q = (x / norm, y / norm, z / norm, w / norm)
    if q[3] < 0.0:
        q = (-q[0], -q[1], -q[2], -q[3])
    return q


def matrix_from_quat(q) -> np.ndarray:
    x, y, z, w = (float(v) for v in q)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        raise ValueError('quaternion must be non-zero')
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def quat_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def yaw_of_quat(q) -> float:
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """R = Rz(yaw) @ Ry(pitch) @ Rx(roll) (ROS / URDF convention)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def tilt_of_normal(normal) -> float:
    """Angle between a surface normal and +Z."""
    n = np.asarray(normal, dtype=float)
    n = n / np.linalg.norm(n)
    return math.acos(max(-1.0, min(1.0, float(n[2]))))


def frame_from_normal_and_axis(normal, axis) -> np.ndarray:
    """Rotation whose Z is ``normal`` and whose X is ``axis`` projected onto the plane."""
    z = np.asarray(normal, dtype=float)
    z = z / np.linalg.norm(z)
    a = np.asarray(axis, dtype=float)
    x = a - np.dot(a, z) * z
    if np.linalg.norm(x) < 1e-9:
        raise ValueError('axis is parallel to the normal')
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


def rotation_aligning_up(up_in_camera) -> np.ndarray:
    """R_base_cam that maps the measured 'up' direction onto +Z.

    Base X is the camera X axis projected onto the horizontal plane (or the
    camera Z axis when the camera X is vertical).  Used for tripod captures
    where only gravity (D435i accelerometer) is known.
    """
    up = np.asarray(up_in_camera, dtype=float)
    up = up / np.linalg.norm(up)
    ref = np.array([1.0, 0.0, 0.0])
    if abs(np.dot(ref, up)) > 0.95:
        ref = np.array([0.0, 0.0, 1.0])
    x = ref - np.dot(ref, up) * up
    x = x / np.linalg.norm(x)
    y = np.cross(up, x)
    # Rows are the base axes expressed in camera coordinates.
    return np.vstack([x, y, up])


# --------------------------------------------------------------------- transforms

def make_transform(rotation, translation) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = np.asarray(rotation, dtype=float)
    t[:3, 3] = np.asarray(translation, dtype=float)
    return t


def transform_from_xyz_quat(xyz, q) -> np.ndarray:
    return make_transform(matrix_from_quat(q), xyz)


def transform_from_xyz_rpy(xyz, rpy) -> np.ndarray:
    return make_transform(rpy_matrix(*rpy), xyz)


def transform_points(transform, points) -> np.ndarray:
    t = np.asarray(transform, dtype=float)
    p = np.asarray(points, dtype=float).reshape(-1, 3)
    return p @ t[:3, :3].T + t[:3, 3]


# -------------------------------------------------------------------- depth image

def depth_to_points(depth, fx, fy, cx, cy, stride: int = 1,
                    min_depth: float = 0.0, max_depth: float = math.inf) -> np.ndarray:
    """Depth image (metres; 0/NaN invalid) -> N x 3 points in the optical frame."""
    d = np.asarray(depth, dtype=np.float32)[::stride, ::stride]
    rows = np.arange(0, depth.shape[0], stride, dtype=np.float32)[:d.shape[0]]
    cols = np.arange(0, depth.shape[1], stride, dtype=np.float32)[:d.shape[1]]
    vv, uu = np.meshgrid(rows, cols, indexing='ij')
    valid = np.isfinite(d) & (d > max(min_depth, 0.0)) & (d < max_depth)
    z = d[valid].astype(float)
    x = (uu[valid] - cx) * z / fx
    y = (vv[valid] - cy) * z / fy
    return np.column_stack([x, y, z])


def median_depth(depths) -> np.ndarray:
    """Pixel-wise median of several depth images; 0/NaN are treated as missing."""
    stack = np.stack([np.asarray(d, dtype=np.float32) for d in depths])
    stack = np.where(np.isfinite(stack) & (stack > 0), stack, np.nan)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', category=RuntimeWarning)   # all-NaN pixels
        out = np.nanmedian(stack, axis=0)
    return out.astype(np.float32)


# -------------------------------------------------------------------------- planes

def fit_plane(points) -> tuple[np.ndarray, np.ndarray]:
    """Least-squares plane -> (centroid, unit normal with normal[2] >= 0)."""
    p = np.asarray(points, dtype=float)
    centroid = p.mean(axis=0)
    _, _, vh = np.linalg.svd(p - centroid, full_matrices=False)
    normal = vh[2]
    if normal[2] < 0:
        normal = -normal
    return centroid, normal / np.linalg.norm(normal)


def plane_distances(points, centroid, normal) -> np.ndarray:
    return (np.asarray(points, dtype=float) - centroid) @ normal


def ransac_plane(points, threshold: float, iterations: int = 100, seed: int = 0):
    """Robust plane -> (centroid, normal, inlier mask) or None."""
    p = np.asarray(points, dtype=float)
    if len(p) < 3:
        return None
    rng = np.random.default_rng(seed)
    best = None
    best_count = 0
    for _ in range(iterations):
        a, b, c = p[rng.choice(len(p), 3, replace=False)]
        n = np.cross(b - a, c - a)
        norm = np.linalg.norm(n)
        if norm < 1e-12:
            continue
        mask = np.abs((p - a) @ (n / norm)) <= threshold
        count = int(mask.sum())
        if count > best_count:
            best, best_count = mask, count
    if best is None or best_count < 3:
        return None
    centroid, normal = fit_plane(p[best])
    mask = np.abs(plane_distances(p, centroid, normal)) <= threshold
    if mask.sum() >= 3:
        centroid, normal = fit_plane(p[mask])
    return centroid, normal, mask


def plane_z_at(centroid, normal, x, y):
    """Height of a (non-vertical) plane at x, y."""
    c, n = np.asarray(centroid, dtype=float), np.asarray(normal, dtype=float)
    return c[2] - (n[0] * (np.asarray(x) - c[0]) + n[1] * (np.asarray(y) - c[1])) / n[2]


# ---------------------------------------------------------------- 2-D rectangles

def oriented_rect(xy) -> tuple[np.ndarray, float, float, float]:
    """Minimum-area rectangle -> (centre, length >= width, width, yaw of long side).

    The yaw is wrapped to (-pi/2, pi/2]; the 180-degree ambiguity is left to
    the caller.
    """
    pts = np.asarray(xy, dtype=np.float32).reshape(-1, 2)
    rect = cv2.minAreaRect(pts)
    corners = cv2.boxPoints(rect).astype(float)
    e1, e2 = corners[1] - corners[0], corners[2] - corners[1]
    l1, l2 = float(np.linalg.norm(e1)), float(np.linalg.norm(e2))
    long_edge = e1 if l1 >= l2 else e2
    yaw = math.atan2(long_edge[1], long_edge[0])
    if yaw <= -math.pi / 2:
        yaw += math.pi
    elif yaw > math.pi / 2:
        yaw -= math.pi
    return np.asarray(rect[0], dtype=float), max(l1, l2), min(l1, l2), yaw


def rect_corners(center, yaw: float, length: float, width: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    half = np.array([[length / 2, width / 2], [-length / 2, width / 2],
                     [-length / 2, -width / 2], [length / 2, -width / 2]])
    rot = np.array([[c, -s], [s, c]])
    return half @ rot.T + np.asarray(center, dtype=float)[:2]


# ------------------------------------------------------------------------- grids

@dataclass(frozen=True)
class Grid:
    """Axis-aligned XY grid; array index [row=iy, col=ix]."""

    x0: float
    y0: float
    resolution: float
    nx: int
    ny: int

    @staticmethod
    def from_bounds(xmin: float, xmax: float, ymin: float, ymax: float, resolution: float) -> 'Grid':
        nx = max(1, int(math.ceil((xmax - xmin) / resolution)))
        ny = max(1, int(math.ceil((ymax - ymin) / resolution)))
        return Grid(xmin, ymin, resolution, nx, ny)

    def cells(self, xy) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        ix = np.floor((xy[:, 0] - self.x0) / self.resolution).astype(np.int64)
        iy = np.floor((xy[:, 1] - self.y0) / self.resolution).astype(np.int64)
        inside = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        return ix, iy, inside

    def centers(self, iy, ix) -> np.ndarray:
        return np.column_stack([self.x0 + (np.asarray(ix) + 0.5) * self.resolution,
                                self.y0 + (np.asarray(iy) + 0.5) * self.resolution])

    def polygon_mask(self, corners_xy) -> np.ndarray:
        """Cells whose centres lie inside a convex XY polygon."""
        pts = (np.asarray(corners_xy, dtype=float) - [self.x0, self.y0]) / self.resolution - 0.5
        mask = np.zeros((self.ny, self.nx), np.uint8)
        cv2.fillPoly(mask, [np.round(pts * 16).astype(np.int32)], 1, lineType=cv2.LINE_8, shift=4)
        return mask.astype(bool)


def rasterize_max(points, grid: Grid) -> np.ndarray:
    """Highest Z per cell; NaN where no point falls."""
    p = np.asarray(points, dtype=float).reshape(-1, 3)
    out = np.full(grid.nx * grid.ny, np.nan, dtype=np.float32)
    if len(p):
        ix, iy, inside = grid.cells(p[:, :2])
        flat = iy[inside] * grid.nx + ix[inside]
        z = p[inside, 2]
        order = np.argsort(z, kind='stable')   # later (higher) writes win
        out[flat[order]] = z[order]
    return out.reshape(grid.ny, grid.nx)


def rasterize_count(points, grid: Grid) -> np.ndarray:
    p = np.asarray(points, dtype=float).reshape(-1, 3)
    if not len(p):
        return np.zeros((grid.ny, grid.nx), np.int32)
    ix, iy, inside = grid.cells(p[:, :2])
    flat = iy[inside] * grid.nx + ix[inside]
    return np.bincount(flat, minlength=grid.nx * grid.ny).astype(np.int32).reshape(grid.ny, grid.nx)


def fill_pinholes(height, min_neighbours: int = 7, iterations: int = 2) -> np.ndarray:
    """Fill isolated missing cells (not 1-cell-wide gaps) with the neighbour mean."""
    h = np.asarray(height, dtype=np.float32).copy()
    kernel = np.ones((3, 3), np.float32)
    kernel[1, 1] = 0
    for _ in range(iterations):
        valid = np.isfinite(h)
        if valid.all():
            break
        total = cv2.filter2D(np.where(valid, h, 0).astype(np.float32), -1, kernel,
                             borderType=cv2.BORDER_CONSTANT)
        count = cv2.filter2D(valid.astype(np.float32), -1, kernel, borderType=cv2.BORDER_CONSTANT)
        fill = ~valid & (count >= min_neighbours)
        if not fill.any():
            break
        h[fill] = total[fill] / count[fill]
    return h


def smooth_valid(height, sigma_cells: float) -> np.ndarray:
    """Gaussian smoothing that ignores NaN cells (normalised convolution)."""
    h = np.asarray(height, dtype=np.float32)
    valid = np.isfinite(h)
    if sigma_cells <= 0:
        return h.copy()
    num = cv2.GaussianBlur(np.where(valid, h, 0).astype(np.float32), (0, 0), sigma_cells)
    den = cv2.GaussianBlur(valid.astype(np.float32), (0, 0), sigma_cells)
    with np.errstate(invalid='ignore', divide='ignore'):
        out = num / den
    out[~valid] = np.nan
    return out


def voxel_downsample(points, voxel: float) -> np.ndarray:
    """Mean point per voxel."""
    p = np.asarray(points, dtype=float).reshape(-1, 3)
    if not len(p) or voxel <= 0:
        return p.copy()
    keys = np.floor(p / voxel).astype(np.int64)
    _, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inverse = inverse.reshape(-1)
    sums = np.zeros((len(counts), 3))
    np.add.at(sums, inverse, p)
    return sums / counts[:, None]
