"""Message helpers that need no ROS import (testable on Windows)."""
from __future__ import annotations

import numpy as np


def stamp_seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def image_to_depth(msg, depth_scale: float = 0.001) -> np.ndarray:
    """sensor_msgs/Image (16UC1 millimetres or 32FC1 metres) -> float32 metres, NaN invalid."""
    if msg.encoding in ('16UC1', 'mono16'):
        dtype, item, scale = ('>u2' if msg.is_bigendian else '<u2'), 2, depth_scale
    elif msg.encoding == '32FC1':
        dtype, item, scale = ('>f4' if msg.is_bigendian else '<f4'), 4, 1.0
    else:
        raise ValueError(f'unsupported depth encoding {msg.encoding!r}')
    if msg.step % item or msg.step < msg.width * item:
        raise ValueError(f'inconsistent depth image step {msg.step} for width {msg.width}')
    raw = np.frombuffer(msg.data, dtype=dtype, count=msg.height * msg.step // item)
    depth = raw.reshape(msg.height, msg.step // item)[:, :msg.width].astype(np.float32) * np.float32(scale)
    depth[~np.isfinite(depth) | (depth <= 0)] = np.nan
    return depth
