"""Robot-at-observation-pose check, identical in spirit to the team's simulators."""
from __future__ import annotations

import math

JOINTS = ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')


def at_joint_target(names, positions, velocities, target, received_at: float, now: float,
                    max_age: float, position_tolerance: float = 0.025,
                    speed_tolerance: float = 0.025) -> bool:
    """Fresh feedback, every joint within tolerance of ``target`` and nearly still.

    Angles are compared modulo 2*pi, as the team's pallet_perception and
    perception_sim do.
    """
    if len(target) != 6 or not 0.0 <= now - received_at < max_age:
        return False
    q = dict(zip(names, positions))
    v = dict(zip(names, velocities))
    for name, goal in zip(JOINTS, target):
        if name not in q or name not in v:
            return False
        if not (math.isfinite(q[name]) and math.isfinite(v[name]) and math.isfinite(goal)):
            return False
        if abs(v[name]) >= speed_tolerance:
            return False
        if abs(math.remainder(q[name] - goal, 2 * math.pi)) >= position_tolerance:
            return False
    return True


def split_targets(flat, size: int = 6) -> list[list[float]]:
    values = [float(v) for v in flat]
    if not values or len(values) % size:
        raise ValueError(f'expected a non-empty multiple of {size} joint values')
    return [values[i:i + size] for i in range(0, len(values), size)]
