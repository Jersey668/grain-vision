"""Bag candidates in one observation region, from a point cloud in base_link.

Geometry-only baseline (no neural network):

1. top-down height map of everything above the truck bed;
2. seams between pillow-shaped bags show up as narrow valleys (morphological
   black-hat) and layer steps as large height gradients -> "core" regions;
3. marker watershed on the height map grows each core back to the seam line;
4. per region: plane fit (tilt), in-plane minimum rectangle (length, width,
   yaw), coverage / visibility / size checks.

Anything uncertain is reported as rejected, never as a candidate: a missed
bag only costs another observation, a wrong candidate costs a failed grasp.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np
from skimage.segmentation import watershed

from .geometry import (Grid, fill_pinholes, frame_from_normal_and_axis, oriented_rect, plane_z_at,
                       quat_from_matrix, ransac_plane, rasterize_max, smooth_valid, tilt_of_normal,
                       voxel_downsample)


@dataclass
class BagParams:
    size: tuple[float, float, float]     # nominal bag_size: length, width, thickness
    truck_top: float                     # Z of the truck bed in base_link
    grid_resolution: float = 0.005
    floor_clearance: float = 0.03
    view_margin: float = 0.15            # look this far beyond the view rectangle
    smooth_sigma: float = 0.006
    seam_depth: float = 0.008            # valley depth that counts as a seam
    seam_kernel: float = 0.0             # closing size; 0 = 0.8 x bag width (must stay below the width)
    step_height: float = 0.03            # height jump that separates regions
    core_erosion: int = 1
    marker_distance: float = 0.0         # seed depth inside a core; 0 = 0.17 x bag width
    min_core_fraction: float = 0.1
    plane_inlier: float = 0.02           # RANSAC threshold for the top-plane fit
    region_outlier: float = 0.05         # cells further than this from the plane belong to another layer
    min_area_ratio: float = 0.5
    max_area_ratio: float = 1.45
    size_tolerance: float = 0.25         # relative, per dimension
    cover_height: float = 0.03
    cover_fraction: float = 0.02
    unknown_fraction: float = 0.25
    max_plane_rms: float = 0.025
    obstacle_voxel: float = 0.02
    min_points: int = 50


@dataclass
class BagDetection:
    center: tuple[float, float, float]                    # bag-body centre (team contract)
    orientation: tuple[float, float, float, float]        # X along length, Z = top normal
    size: tuple[float, float, float]                      # measured length, width; nominal thickness
    top_center: tuple[float, float, float]
    normal: tuple[float, float, float]
    yaw: float
    tilt: float
    area: float
    plane_rms: float
    confidence: float
    candidate: bool
    reason: str
    footprint_xy: list = field(default_factory=list)


@dataclass
class BagScene:
    detections: list
    obstacle_points: np.ndarray
    grid: Grid | None = None
    height: np.ndarray | None = None
    labels: np.ndarray | None = None

    @property
    def candidates(self) -> list:
        return [d for d in self.detections if d.candidate]


def _corners(center, axis_x, axis_y, length: float, width: float) -> np.ndarray:
    c, ax, ay = (np.asarray(v, dtype=float) for v in (center, axis_x, axis_y))
    return np.array([c + sx * length / 2 * ax + sy * width / 2 * ay
                     for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))])


def _segment(raw: np.ndarray, valid: np.ndarray, p: BagParams, res: float):
    """Region labels: 0 = no data, >= 1 = one region per seed."""
    length, width, _ = p.size
    # The closing must bridge the shallow basin where four bags meet, yet fit
    # inside one bag top (a bag narrower than the kernel would vanish).
    seam_kernel = p.seam_kernel if p.seam_kernel > 0 else 0.8 * width
    marker_distance = p.marker_distance if p.marker_distance > 0 else 0.17 * width
    smooth = smooth_valid(raw, p.smooth_sigma / res)
    hi = float(np.nanmax(smooth))
    # Missing cells count as "high": the closing then also bridges seam ends at
    # the edge of a pile, and outer rims become edges instead of a core ring
    # that would connect neighbouring bags.  Seeds regrow over the rims later.
    base = np.where(valid, smooth, hi).astype(np.float32)
    k = max(3, int(round(seam_kernel / res)) | 1)
    closed = cv2.morphologyEx(base, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
    gradient = cv2.morphologyEx(base, cv2.MORPH_GRADIENT, np.ones((3, 3), np.uint8))
    edges = ~valid | ((closed - base) > p.seam_depth) | (gradient > p.step_height)
    core = (~edges).astype(np.uint8)
    if p.core_erosion > 0:
        core = cv2.erode(core, np.ones((3, 3), np.uint8), iterations=p.core_erosion)
    markers = np.zeros(core.shape, np.int32)
    label = 1
    # Seeds = parts of the cores far from any edge.  Where four bags meet, the
    # seam valley is shallow and cores touch through thin bridges; the
    # distance threshold cuts those bridges.
    dist = cv2.distanceTransform(core, cv2.DIST_L2, 5)
    peaks = (dist >= marker_distance / res).astype(np.uint8)
    count, comp, stats, _ = cv2.connectedComponentsWithStats(peaks, connectivity=8)
    for i in range(1, count):
        if stats[i, cv2.CC_STAT_AREA] >= 4:
            markers[comp == i] = label
            label += 1
    # Narrow cores without a seed (e.g. a partly covered bag) get their own,
    # so they are not swallowed by a neighbour.
    count, comp, stats, _ = cv2.connectedComponentsWithStats(core, connectivity=4)
    min_cells = p.min_core_fraction * length * width / res ** 2
    for i in range(1, count):
        if stats[i, cv2.CC_STAT_AREA] >= min_cells:
            region = comp == i
            if not (markers[region] >= 1).any():
                markers[region] = label
                label += 1
    if label == 1:
        return None
    # Flood by height (not by neighbour difference as cv2.watershed does):
    # each seed grows downhill over its own rim and meets its neighbour at
    # the bottom of the seam between them.
    return watershed(np.where(valid, -smooth, 0.0), markers, mask=valid)


def detect_bags(points, params: BagParams, view_center, view_half_extents) -> BagScene:
    p = params
    length_n, width_n, thickness = (float(v) for v in p.size)
    cx, cy = (float(v) for v in view_center)
    hx, hy = (float(v) for v in view_half_extents)
    margin, res = p.view_margin, p.grid_resolution

    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    in_box = (np.abs(pts[:, 0] - cx) <= hx + margin) & (np.abs(pts[:, 1] - cy) <= hy + margin)
    above = in_box & (pts[:, 2] > p.truck_top + p.floor_clearance)
    pts = pts[above]
    obstacle = voxel_downsample(pts, p.obstacle_voxel)
    if len(pts) < p.min_points:
        return BagScene([], obstacle)

    grid = Grid.from_bounds(cx - hx - margin, cx + hx + margin, cy - hy - margin, cy + hy + margin, res)
    raw = fill_pinholes(rasterize_max(pts, grid))
    valid = np.isfinite(raw)
    labels = _segment(raw, valid, p, res)
    if labels is None:
        return BagScene([], obstacle, grid, raw, None)

    def in_view(corners) -> bool:
        return bool(np.all(np.abs(corners[:, 0] - cx) <= hx + 1e-3)
                    and np.all(np.abs(corners[:, 1] - cy) <= hy + 1e-3))

    detections = []
    for label in range(1, int(labels.max()) + 1):
        iy, ix = np.nonzero(labels == label)
        if len(iy) < 10:
            continue
        z = raw[iy, ix].astype(float)
        ok = np.isfinite(z)
        cloud = np.column_stack([grid.centers(iy, ix)[ok], z[ok]])
        if len(cloud) < 10:
            continue
        plane = ransac_plane(cloud, p.plane_inlier, iterations=60)
        if plane is None:
            continue
        centroid, normal, inliers = plane
        if inliers.sum() < 10:
            continue
        # Size/area use the whole watershed region (the dome rim lies outside
        # the inlier band); only cells at another layer are dropped.
        keep = np.abs((cloud - centroid) @ normal) <= p.region_outlier
        iy, ix = iy[ok][keep], ix[ok][keep]
        cloud = cloud[keep]
        resid = (cloud - centroid) @ normal
        rms = float(np.sqrt(np.mean(resid ** 2)))
        ref = np.array([1.0, 0.0, 0.0]) if abs(normal[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
        e1 = ref - np.dot(ref, normal) * normal
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(normal, e1)
        rel = cloud - centroid
        c2, length, width, theta = oriented_rect(np.column_stack([rel @ e1, rel @ e2]))
        length += res
        width += res
        axis = math.cos(theta) * e1 + math.sin(theta) * e2
        if axis[0] < -1e-9 or (abs(axis[0]) <= 1e-9 and axis[1] < 0):
            axis = -axis
        rotation = frame_from_normal_and_axis(normal, axis)
        axis_y = rotation[:, 1]
        plane_center = centroid + c2[0] * e1 + c2[1] * e2
        top_center = plane_center + normal * max(0.0, float(np.percentile(resid, 95)))
        center = top_center - normal * thickness / 2
        area = len(iy) * res ** 2
        footprint = _corners(plane_center, axis, axis_y, length, width)[:, :2]

        reason = ''
        area_ratio = area / (length_n * width_n)
        if area_ratio > p.max_area_ratio:
            reason = '可能是多袋合并，无法分开'
        elif not in_view(footprint):
            reason = '不完全在观察区域内'
        else:
            probe = _corners(plane_center, axis, axis_y, max(length, 0.95 * length_n) - 0.02,
                             max(width, 0.95 * width_n) - 0.02)[:, :2]
            mask = grid.polygon_mask(probe)
            cells = int(mask.sum())
            gy, gx = np.nonzero(mask)
            expected = plane_z_at(centroid, normal, *grid.centers(gy, gx).T) if cells else np.array([])
            observed = raw[gy, gx]
            unknown = float(np.mean(~np.isfinite(observed))) if cells else 1.0
            higher = float(np.mean(np.isfinite(observed) & (observed > expected + p.cover_height))) if cells else 0.0
            if higher > p.cover_fraction:
                reason = '被其他袋压住'
            elif unknown > p.unknown_fraction:
                reason = '周围有大片看不见的区域'
            elif area_ratio < p.min_area_ratio:
                reason = '只看到一小部分'
            elif (abs(length - length_n) > p.size_tolerance * length_n
                  or abs(width - width_n) > p.size_tolerance * width_n):
                reason = f'尺寸不符（实测 {length:.2f}×{width:.2f} m）'
            elif rms > p.max_plane_rms:
                reason = '顶面不平整'

        s_size = math.exp(-((length - length_n) / (0.25 * length_n)) ** 2
                          - ((width - width_n) / (0.25 * width_n)) ** 2)
        rect_fill = min(1.0, area / max(length * width, 1e-9))
        s_plane = max(0.0, min(1.0, 1.0 - rms / p.max_plane_rms))
        confidence = s_size * (0.7 + 0.3 * rect_fill) * (0.8 + 0.2 * s_plane)

        detections.append(BagDetection(
            center=tuple(float(v) for v in center), orientation=quat_from_matrix(rotation),
            size=(float(length), float(width), thickness),
            top_center=tuple(float(v) for v in top_center), normal=tuple(float(v) for v in normal),
            yaw=math.atan2(axis[1], axis[0]), tilt=tilt_of_normal(normal), area=area, plane_rms=rms,
            confidence=float(confidence), candidate=not reason, reason=reason or '可搬运',
            footprint_xy=footprint.tolist()))

    detections.sort(key=lambda d: -d.top_center[2])
    return BagScene(detections, obstacle, grid, raw, labels)
