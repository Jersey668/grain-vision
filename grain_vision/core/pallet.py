"""Per-frame pallet measurement from a point cloud in base_link.

The result feeds the team's ``assess_pallet()`` (stability window, zone,
tilt, height checks), so this module only measures one frame.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from .geometry import (Grid, angle_distance, frame_from_normal_and_axis, oriented_rect,
                       plane_z_at, quat_from_matrix, rasterize_count, ransac_plane,
                       tilt_of_normal, wrap_angle)
from .stack import estimate_loaded_bags


@dataclass
class PalletParams:
    size: tuple[float, float]            # nominal pallet_size (local x, local y)
    height: float                        # pallet_height
    ground_z: float
    zone_center: tuple[float, float]
    zone_size: tuple[float, float]
    bag_size: tuple[float, float, float] = (0.36, 0.24, 0.10)
    bags_per_layer: int = 5
    reference_yaw: float = 0.0
    zone_margin: float = 0.10
    grid_resolution: float = 0.005
    close_size: float = 0.06             # bridges deck-board gaps
    body_fraction: float = 0.3           # points above ground_z + 0.3 * height belong to pallet/load
    max_stack_height: float = 2.0
    size_tolerance: float = 0.06
    top_band: float = 0.03
    min_top_points: int = 50
    empty_clearance: float = 0.03
    empty_margin: float = 0.03
    empty_max_area: float = 0.005
    min_points: int = 200


@dataclass
class PalletMeasurement:
    found: bool
    message: str
    position: tuple[float, float, float] = (0.0, 0.0, 0.0)      # top-surface centre
    orientation: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)
    yaw: float = 0.0
    tilt: float = 0.0
    measured_size: tuple[float, float] = (0.0, 0.0)            # along local x, local y
    load_area: float = 0.0
    load_height: float = 0.0
    loaded_bags: int = 0
    layers: int = 0
    top_layer_bags: int = 0
    confidence: float = 0.0
    top_points: int = 0
    corners_xy: list = field(default_factory=list)


def _yaw_candidates(yaw_long: float, length: float, width: float, size):
    """(yaw, extent along local x, extent along local y) for each admissible pallet frame."""
    sx, sy = size
    if abs(sx - sy) <= 0.02:
        return [(wrap_angle(yaw_long + k * math.pi / 2), length if k % 2 == 0 else width,
                 width if k % 2 == 0 else length) for k in range(4)]
    if sx > sy:
        return [(wrap_angle(yaw_long), length, width), (wrap_angle(yaw_long + math.pi), length, width)]
    return [(wrap_angle(yaw_long + math.pi / 2), width, length),
            (wrap_angle(yaw_long - math.pi / 2), width, length)]


def measure_pallet(points, params: PalletParams, reference_yaw: float | None = None) -> PalletMeasurement:
    p = params
    ref = p.reference_yaw if reference_yaw is None else reference_yaw
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    top_nominal = p.ground_z + p.height
    cx, cy = p.zone_center
    hx, hy = p.zone_size[0] / 2 + p.zone_margin, p.zone_size[1] / 2 + p.zone_margin
    keep = ((np.abs(pts[:, 0] - cx) <= hx) & (np.abs(pts[:, 1] - cy) <= hy)
            & (pts[:, 2] >= p.ground_z + p.body_fraction * p.height)
            & (pts[:, 2] <= top_nominal + p.max_stack_height))
    pts = pts[keep]
    if len(pts) < p.min_points:
        return PalletMeasurement(False, f'作业区内没有托盘（作业区内高于地面的点只有 {len(pts)} 个）')

    grid = Grid.from_bounds(cx - hx, cx + hx, cy - hy, cy + hy, p.grid_resolution)
    occupied = (rasterize_count(pts, grid) > 0).astype(np.uint8)
    k = max(1, int(round(p.close_size / p.grid_resolution))) | 1
    occupied = cv2.morphologyEx(occupied, cv2.MORPH_CLOSE, np.ones((k, k), np.uint8))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(occupied, connectivity=8)
    if count <= 1:
        return PalletMeasurement(False, '作业区内没有托盘')
    biggest = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    iy, ix = np.nonzero(labels == biggest)
    body_area = len(iy) * p.grid_resolution ** 2
    centre, length, width, yaw_long = oriented_rect(grid.centers(iy, ix))
    length += p.grid_resolution
    width += p.grid_resolution

    yaw, along_x, along_y = min(_yaw_candidates(yaw_long, length, width, p.size),
                                key=lambda c: angle_distance(c[0], ref))
    sx, sy = p.size
    dev = max(abs(along_x - sx), abs(along_y - sy))
    if dev > p.size_tolerance:
        return PalletMeasurement(False, f'托盘尺寸与配置不符：实测 {along_x:.2f}×{along_y:.2f} m，'
                                        f'配置 {sx:.2f}×{sy:.2f} m', yaw=yaw,
                                 measured_size=(along_x, along_y))

    c, s = math.cos(yaw), math.sin(yaw)
    du, dv = pts[:, 0] - centre[0], pts[:, 1] - centre[1]
    u, v = c * du + s * dv, -s * du + c * dv
    inner = (np.abs(u) <= sx / 2 - 0.02) & (np.abs(v) <= sy / 2 - 0.02)
    band = inner & (np.abs(pts[:, 2] - top_nominal) <= p.top_band)
    top_pts = pts[band]
    plane = ransac_plane(top_pts, 0.008) if len(top_pts) >= p.min_top_points else None
    if plane is None:
        plane_c, normal = np.array([centre[0], centre[1], top_nominal]), np.array([0.0, 0.0, 1.0])
        top_quality = 0.7
    else:
        plane_c, normal, _ = plane
        top_quality = 1.0
    top_z = float(plane_z_at(plane_c, normal, centre[0], centre[1]))
    rotation = frame_from_normal_and_axis(normal, (c, s, 0.0))

    # Load on the pallet: anything clearly above the top surface, away from the rim.
    rel = pts[:, 2] - plane_z_at(plane_c, normal, pts[:, 0], pts[:, 1])
    on_load = ((np.abs(u) <= sx / 2 - p.empty_margin) & (np.abs(v) <= sy / 2 - p.empty_margin)
               & (rel > p.empty_clearance))
    load_area = 0.0
    if on_load.any():
        cells = np.unique(np.floor(np.column_stack([u[on_load], v[on_load]]) / p.grid_resolution)
                          .astype(np.int64), axis=0)
        load_area = len(cells) * p.grid_resolution ** 2
    loaded, layers, top_count, load_height = 0, 0, 0, 0.0
    if load_area > p.empty_max_area:
        load_height = float(np.percentile(rel[on_load], 98))
        loaded, layers, top_count = estimate_loaded_bags(
            np.column_stack([u[on_load], v[on_load]]), rel[on_load], p.bag_size, p.bags_per_layer)

    fill = min(1.0, body_area / (sx * sy))
    confidence = max(0.0, min(1.0, fill * (1.0 - 0.5 * dev / p.size_tolerance) * top_quality))
    corners = [(centre[0] + c * a - s * b, centre[1] + s * a + c * b)
               for a, b in ((sx / 2, sy / 2), (-sx / 2, sy / 2), (-sx / 2, -sy / 2), (sx / 2, -sy / 2))]
    return PalletMeasurement(
        True, '托盘已测量', position=(float(centre[0]), float(centre[1]), top_z),
        orientation=quat_from_matrix(rotation), yaw=yaw, tilt=tilt_of_normal(normal),
        measured_size=(along_x, along_y), load_area=load_area, load_height=load_height,
        loaded_bags=loaded, layers=layers, top_layer_bags=top_count, confidence=confidence,
        top_points=int(len(top_pts)), corners_xy=corners)


class PalletTracker:
    """Assigns pallet IDs: a new ID when the pallet disappears or jumps."""

    def __init__(self, jump_distance: float = 0.10, jump_yaw: float = 0.2, miss_limit: int = 5):
        self.jump_distance, self.jump_yaw, self.miss_limit = jump_distance, jump_yaw, miss_limit
        self.counter = 0
        self.current: str | None = None
        self.last_position = None
        self.last_yaw: float | None = None
        self.misses = 0

    def update(self, position, yaw: float) -> str:
        self.misses = 0
        jumped = (self.last_position is None
                  or math.dist(position[:2], self.last_position[:2]) > self.jump_distance
                  or angle_distance(yaw, self.last_yaw) > self.jump_yaw)
        if self.current is None or jumped:
            self.counter += 1
            self.current = f'pallet_{self.counter:04d}'
        self.last_position, self.last_yaw = tuple(position), yaw
        return self.current

    def miss(self) -> bool:
        """Record a frame without a pallet; True once the track is dropped."""
        self.misses += 1
        if self.misses >= self.miss_limit:
            self.reset()
            return True
        return False

    def reset(self) -> None:
        self.current, self.last_position, self.last_yaw, self.misses = None, None, None, 0
