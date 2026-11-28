"""Bag count on a pallet from the visible top of the stack (full-pallet check)."""
from __future__ import annotations

import numpy as np


def estimate_loaded_bags(uv, heights, bag_size, bags_per_layer: int = 5,
                         resolution: float = 0.01) -> tuple[int, int, int]:
    """Estimate (loaded_bags, layers, top_layer_count).

    ``uv`` are pallet-local XY coordinates and ``heights`` the height above
    the pallet top surface of points that lie on the load.  Layers come from
    the stack height divided by the nominal bag thickness; the top layer is
    counted from its visible area.  Soft bags compress, so this is an
    estimate (see docs/INTERFACE.md section 5).
    """
    h = np.asarray(heights, dtype=float).reshape(-1)
    if not len(h):
        return 0, 0, 0
    length, width, thickness = (float(v) for v in bag_size)
    top = float(np.percentile(h, 95))
    layers = max(1, int(round(top / thickness)))
    on_top = h > (layers - 0.5) * thickness
    cells = np.unique(np.floor(np.asarray(uv, dtype=float)[on_top] / resolution).astype(np.int64), axis=0)
    area = len(cells) * resolution * resolution
    top_count = int(round(area / (length * width)))
    top_count = min(max(top_count, 1), int(bags_per_layer))
    return (layers - 1) * int(bags_per_layer) + top_count, layers, top_count
