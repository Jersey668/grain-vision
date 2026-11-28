"""Run the detectors on a saved frame (.npz from capture_realsense.py or the node's debug_dir).

    python tools/detect_offline.py captures/pile_000.npz --bag-size 0.36 0.24 0.10
    python tools/detect_offline.py captures/pallet_000.npz --pallet 0.78 0.78 0.12

Frames from the ROS node carry T_base_cam and are processed in base_link.
Tripod captures have no robot pose: "up" comes from the D435i accelerometer
(or the largest plane), the floor is put at z = 0 and the view rectangle is
the extent of everything above the floor.  Writes <frame>_bags.png /
<frame>_pallet.png next to the input (or to --out).
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from grain_vision.core import (BagParams, PalletParams, detect_bags, depth_to_points,  # noqa: E402
                               measure_pallet, transform_points)
from grain_vision.core.geometry import make_transform, ransac_plane, rotation_aligning_up  # noqa: E402
from grain_vision.core.io import load_frame  # noqa: E402


def base_from_frame(frame: dict, floor_percentile: float):
    """(T_base_cam, floor_z, how)."""
    if frame['T_base_cam'] is not None:
        return np.asarray(frame['T_base_cam']), None, 'T_base_cam from file'
    cam = depth_to_points(frame['depth'], frame['fx'], frame['fy'], frame['cx'], frame['cy'],
                          stride=2, min_depth=0.2, max_depth=4.0)
    if frame['accel'] is not None and np.linalg.norm(frame['accel']) > 5:
        up, how = np.asarray(frame['accel'], dtype=float), 'up from accelerometer'
    else:
        plane = ransac_plane(cam, 0.01, iterations=200)
        if plane is None:
            raise SystemExit('既没有加速度计数据，也找不到地面平面')
        _, normal, _ = plane
        up = normal if np.dot(normal, -cam.mean(axis=0)) > 0 else -normal
        how = 'up from largest plane'
    rot = rotation_aligning_up(up)
    z = (cam @ rot.T)[:, 2]
    floor = float(np.percentile(z, floor_percentile))
    return make_transform(rot, (0.0, 0.0, -floor)), 0.0, how + f', floor at {floor_percentile}th percentile'


def to_pixels(grid, xy, scale):
    xy = np.asarray(xy, dtype=float)
    col = (xy[:, 0] - grid.x0) / grid.resolution
    row = grid.ny - 1 - (xy[:, 1] - grid.y0) / grid.resolution
    return np.round(np.column_stack([col, row]) * scale).astype(np.int32)


def draw_bags(scene, path: Path, scale: int = 3) -> None:
    grid, height = scene.grid, scene.height
    valid = np.isfinite(height)
    norm = np.zeros(height.shape, np.uint8)
    if valid.any():
        lo, hi = np.nanmin(height), np.nanmax(height)
        norm[valid] = (30 + 225 * (height[valid] - lo) / max(hi - lo, 1e-6)).astype(np.uint8)
    img = cv2.applyColorMap(np.flipud(norm), cv2.COLORMAP_VIRIDIS)
    img[np.flipud(~valid)] = 0
    if scene.labels is not None:
        lab = np.flipud(scene.labels).astype(np.int32)
        edge = (np.abs(np.diff(lab, axis=0, prepend=lab[:1])) + np.abs(np.diff(lab, axis=1, prepend=lab[:, :1]))) > 0
        img[edge] = (255, 255, 255)
    img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    for i, d in enumerate(scene.detections):
        colour = (0, 220, 0) if d.candidate else (0, 0, 255)
        pts = to_pixels(grid, d.footprint_xy, scale)
        cv2.polylines(img, [pts], True, colour, 2)
        cx, cy = pts.mean(axis=0).astype(int)
        cv2.putText(img, str(i), (cx - 6, cy + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2)
    cv2.imwrite(str(path), img)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('frame', type=Path)
    ap.add_argument('--bag-size', type=float, nargs=3, default=(0.36, 0.24, 0.10), metavar=('L', 'W', 'H'))
    ap.add_argument('--pallet', type=float, nargs=3, metavar=('X', 'Y', 'H'),
                    help='measure a pallet of this nominal size instead of bags')
    ap.add_argument('--view', type=float, nargs=4, metavar=('CX', 'CY', 'HX', 'HY'),
                    help='view rectangle in base coordinates (default: extent above the floor)')
    ap.add_argument('--floor-z', type=float, help='floor / truck bed height in base coordinates')
    ap.add_argument('--floor-percentile', type=float, default=2.0)
    ap.add_argument('--out', type=Path, help='output folder (default: next to the frame)')
    args = ap.parse_args()

    frame = load_frame(args.frame)
    transform, floor, how = base_from_frame(frame, args.floor_percentile)
    if args.floor_z is not None:
        floor = args.floor_z
    points = transform_points(transform, depth_to_points(frame['depth'], frame['fx'], frame['fy'], frame['cx'],
                                                         frame['cy'], min_depth=0.2, max_depth=4.0))
    if floor is None:
        floor = float(np.percentile(points[:, 2], args.floor_percentile))
    print(f'{args.frame.name}: {len(points)} points, {how}, floor z = {floor:.3f} m')
    above = points[points[:, 2] > floor + 0.05]
    if args.view:
        cx, cy, hx, hy = args.view
    elif len(above):
        lo, hi = above[:, :2].min(axis=0), above[:, :2].max(axis=0)
        (cx, cy), (hx, hy) = (lo + hi) / 2, (hi - lo) / 2
    else:
        raise SystemExit('地面以上没有点')
    out_dir = args.out or args.frame.parent
    out_dir.mkdir(parents=True, exist_ok=True)

    if args.pallet:
        sx, sy, h = args.pallet
        params = PalletParams(size=(sx, sy), height=h, ground_z=floor, zone_center=(cx, cy),
                              zone_size=(2 * hx, 2 * hy), bag_size=tuple(args.bag_size))
        m = measure_pallet(points, params)
        print(f'found={m.found} {m.message}')
        if m.found:
            print(f'  top centre {np.round(m.position, 3)} yaw {m.yaw:.3f} rad tilt {np.degrees(m.tilt):.1f} deg '
                  f'size {np.round(m.measured_size, 3)} loaded {m.loaded_bags} (layers {m.layers}) '
                  f'confidence {m.confidence:.2f}')
        return

    params = BagParams(size=tuple(args.bag_size), truck_top=floor)
    scene = detect_bags(points, params, (cx, cy), (hx, hy))
    print(f'view centre ({cx:.2f}, {cy:.2f}) half ({hx:.2f}, {hy:.2f}); '
          f'{len(scene.candidates)} candidates / {len(scene.detections)} regions')
    for i, d in enumerate(scene.detections):
        print(f'  [{i}] {"可搬运" if d.candidate else "拒绝"}  {d.reason:<16} '
              f'centre {np.round(d.center, 3)} size {d.size[0]:.2f}x{d.size[1]:.2f} '
              f'yaw {np.degrees(d.yaw):6.1f} tilt {np.degrees(d.tilt):4.1f} conf {d.confidence:.2f}')
    if scene.grid is not None:
        target = out_dir / f'{args.frame.stem}_bags.png'
        draw_bags(scene, target)
        print(f'图像：{target}')


if __name__ == '__main__':
    main()
