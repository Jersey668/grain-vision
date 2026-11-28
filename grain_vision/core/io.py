"""One-file-per-observation format shared by the capture tool, the ROS node's
debug dump and the offline runner (``.npz``).

Keys: ``depth`` (float32 metres, 0/NaN invalid), ``intrinsics`` [fx, fy, cx, cy],
optional ``T_base_cam`` (4x4), ``accel`` (3, camera frame, m/s^2),
``color`` (HxWx3 BGR uint8), ``color_intrinsics``, ``meta`` (JSON string).
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np


def save_frame(path, depth, intrinsics, T_base_cam=None, accel=None, color=None,
               color_intrinsics=None, meta: dict | None = None) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    data = {'depth': np.asarray(depth, dtype=np.float32),
            'intrinsics': np.asarray(intrinsics, dtype=float),
            'meta': np.array(json.dumps(meta or {}, ensure_ascii=False))}
    if T_base_cam is not None:
        data['T_base_cam'] = np.asarray(T_base_cam, dtype=float)
    if accel is not None:
        data['accel'] = np.asarray(accel, dtype=float)
    if color is not None:
        data['color'] = np.asarray(color, dtype=np.uint8)
    if color_intrinsics is not None:
        data['color_intrinsics'] = np.asarray(color_intrinsics, dtype=float)
    np.savez_compressed(path, **data)
    return path


def load_frame(path) -> dict:
    with np.load(Path(path), allow_pickle=False) as npz:
        out = {key: npz[key] for key in npz.files}
    out['meta'] = json.loads(str(out['meta'])) if 'meta' in out else {}
    fx, fy, cx, cy = (float(v) for v in out['intrinsics'])
    out.update(fx=fx, fy=fy, cx=cx, cy=cy)
    for key in ('T_base_cam', 'accel', 'color', 'color_intrinsics'):
        out.setdefault(key, None)
    return out
