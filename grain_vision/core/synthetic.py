"""Synthetic depth scenes (pallets, pillow-shaped bags) for unit tests.

Not used to tune parameters: those come from real D435i data.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Box:
    center_xy: tuple[float, float]
    yaw: float
    size: tuple[float, float, float]      # length (local x), width (local y), thickness
    z_bottom: float
    dome: float = 0.0                     # edges are this much lower than the centre
    tilt: tuple[float, float] = (0.0, 0.0)  # slope angles along local x and local y

    def top(self, x, y):
        """Top-surface height at x, y (NaN outside the footprint)."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = x - self.center_xy[0], y - self.center_xy[1]
        u, v = c * dx + s * dy, -s * dx + c * dy
        length, width, thickness = self.size
        inside = (np.abs(u) <= length / 2) & (np.abs(v) <= width / 2)
        shape = (np.clip(1 - (2 * u / length) ** 2, 0, 1) * np.clip(1 - (2 * v / width) ** 2, 0, 1))
        z = (self.z_bottom + thickness - self.dome + self.dome * shape
             + math.tan(self.tilt[0]) * u + math.tan(self.tilt[1]) * v)
        return np.where(inside, z, np.nan)

    @property
    def top_z(self) -> float:
        return self.z_bottom + self.size[2]


def bag(center_xy, yaw, size, z_bottom, dome=0.03, tilt=(0.0, 0.0)) -> Box:
    return Box(tuple(center_xy), yaw, tuple(size), z_bottom, dome, tuple(tilt))


def pallet(center_xy, yaw, size_xy, height, ground_z, boards: int = 5, gap: float = 0.04) -> list[Box]:
    """Deck boards running along local x; gaps between them show the ground."""
    sx, sy = size_xy
    board_w = (sy - (boards - 1) * gap) / boards
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for i in range(boards):
        v = -sy / 2 + board_w / 2 + i * (board_w + gap)
        out.append(Box((center_xy[0] - s * v, center_xy[1] + c * v), yaw, (sx, board_w, height), ground_z))
    return out


def layer_on_pallet(pallet_center_xy, pallet_yaw, pallet_top, bag_size, layer: int = 0,
                    dome: float = 0.03) -> list[Box]:
    """One layer of the team's "two across + three along" recipe (layer B mirrors Y)."""
    length, width, thickness = bag_size
    sign = 1.0 if layer % 2 == 0 else -1.0
    local = [((-length / 2, length / 2), 0.0), ((length / 2, length / 2), 0.0),
             ((-width, -width / 2), math.pi / 2), ((0.0, -width / 2), math.pi / 2),
             ((width, -width / 2), math.pi / 2)]
    c, s = math.cos(pallet_yaw), math.sin(pallet_yaw)
    out = []
    for (u, v), yaw in local:
        v *= sign
        xy = (pallet_center_xy[0] + c * u - s * v, pallet_center_xy[1] + s * u + c * v)
        out.append(bag(xy, pallet_yaw + yaw, bag_size, pallet_top + layer * thickness, dome))
    return out


def heightfield(boxes, ground_z: float, bounds, resolution: float):
    xmin, xmax, ymin, ymax = bounds
    xs = np.arange(xmin + resolution / 2, xmax, resolution)
    ys = np.arange(ymin + resolution / 2, ymax, resolution)
    zmap = np.full((len(ys), len(xs)), ground_z, dtype=float)
    for box in boxes:
        r = 0.5 * math.hypot(box.size[0], box.size[1]) + resolution
        i0 = max(0, int((box.center_xy[1] - r - ymin) / resolution))
        i1 = min(len(ys), int((box.center_xy[1] + r - ymin) / resolution) + 1)
        j0 = max(0, int((box.center_xy[0] - r - xmin) / resolution))
        j1 = min(len(xs), int((box.center_xy[0] + r - xmin) / resolution) + 1)
        if i0 >= i1 or j0 >= j1:
            continue
        X, Y = np.meshgrid(xs[j0:j1], ys[i0:i1])
        top = box.top(X, Y)
        window = zmap[i0:i1, j0:j1]
        np.copyto(window, top, where=np.isfinite(top) & (top > window))
    return zmap, xs, ys


def look_down_camera(position, yaw: float = 0.0) -> np.ndarray:
    """T_base_cam for an optical frame looking straight down (-Z of base)."""
    c, s = math.cos(yaw), math.sin(yaw)
    t = np.eye(4)
    t[:3, :3] = np.array([[c, s, 0.0], [s, -c, 0.0], [0.0, 0.0, -1.0]])
    t[:3, 3] = position
    return t


@dataclass
class Intrinsics:
    width: int = 848
    height: int = 480
    fx: float = 430.0
    fy: float = 430.0
    cx: float = 424.0
    cy: float = 240.0

    @property
    def values(self):
        return (self.fx, self.fy, self.cx, self.cy)


def render_depth(boxes, ground_z: float, bounds, T_base_cam, intr: Intrinsics = Intrinsics(),
                 sample_resolution: float = 0.0015, noise: float = 0.0, seed: int = 0) -> np.ndarray:
    """Z-buffer splat of a height field into a depth image (metres, 0 = invalid).

    ``noise`` is the 1-sigma depth error at 1 m; it grows with depth squared,
    roughly like an active stereo camera.
    """
    zmap, xs, ys = heightfield(boxes, ground_z, bounds, sample_resolution)
    X, Y = np.meshgrid(xs, ys)
    pts = np.column_stack([X.ravel(), Y.ravel(), zmap.ravel()])
    rot, trans = T_base_cam[:3, :3], T_base_cam[:3, 3]
    cam = (pts - trans) @ rot
    front = cam[:, 2] > 0.05
    cam = cam[front]
    u = np.floor(intr.fx * cam[:, 0] / cam[:, 2] + intr.cx).astype(np.int64)
    v = np.floor(intr.fy * cam[:, 1] / cam[:, 2] + intr.cy).astype(np.int64)
    ok = (u >= 0) & (u < intr.width) & (v >= 0) & (v < intr.height)
    u, v, z = u[ok], v[ok], cam[ok, 2]
    depth = np.full(intr.width * intr.height, np.inf, dtype=np.float32)
    order = np.argsort(-z, kind='stable')        # nearest written last wins
    depth[(v * intr.width + u)[order]] = z[order]
    depth = depth.reshape(intr.height, intr.width)
    holes = ~np.isfinite(depth)
    if holes.any():
        nearest = cv2.erode(np.where(holes, np.float32(1e6), depth), np.ones((3, 3), np.uint8))
        depth = np.where(holes & (nearest < 1e5), nearest, depth)
    depth[~np.isfinite(depth) | (depth > 1e5)] = 0.0
    if noise > 0:
        rng = np.random.default_rng(seed)
        valid = depth > 0
        depth[valid] += rng.normal(0.0, 1.0, valid.sum()) * noise * depth[valid] ** 2
    return depth.astype(np.float32)
