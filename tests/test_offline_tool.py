"""The offline runner on a synthetic tripod capture (no T_base_cam, accelerometer only)."""
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

from grain_vision.core.geometry import rpy_matrix
from grain_vision.core.io import save_frame
from grain_vision.core.synthetic import bag, look_down_camera, render_depth

ROOT = Path(__file__).resolve().parents[1]


def test_detect_offline_on_tilted_tripod_shot(tmp_path):
    boxes = [bag((dx, dy), 0.0, (0.36, 0.24, 0.10), 0.0) for dx in (-0.2, 0.2) for dy in (0.0,)]
    cam = look_down_camera((0.0, 0.0, 1.1))
    tilt = rpy_matrix(math.radians(12), 0.0, 0.0)          # camera not quite level
    cam[:3, :3] = cam[:3, :3] @ tilt
    depth = render_depth(boxes, 0.0, (-1.2, 1.2, -1.0, 1.0), cam, noise=0.001)
    up_in_cam = cam[:3, :3].T @ np.array([0.0, 0.0, 9.81])  # accelerometer reads +g upward
    path = save_frame(tmp_path / 'shot.npz', depth, (430.0, 430.0, 424.0, 240.0), accel=up_in_cam)
    result = subprocess.run([sys.executable, str(ROOT / 'tools' / 'detect_offline.py'), str(path),
                             '--view', '0', '0', '0.45', '0.2'],
                            capture_output=True, text=True, encoding='utf-8', cwd=ROOT,
                            env={'PYTHONIOENCODING': 'utf-8', **__import__('os').environ})
    assert result.returncode == 0, result.stderr
    assert '2 candidates' in result.stdout, result.stdout
    assert (tmp_path / 'shot_bags.png').exists()
