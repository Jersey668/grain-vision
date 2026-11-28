"""Pure algorithms (numpy + OpenCV). Never import ROS here."""
from .bags import BagDetection, BagParams, BagScene, detect_bags
from .gating import JOINTS, at_joint_target, split_targets
from .geometry import (depth_to_points, median_depth, quat_from_matrix, transform_from_xyz_quat,
                       transform_from_xyz_rpy, transform_points)
from .pallet import PalletMeasurement, PalletParams, PalletTracker, measure_pallet
from .stack import estimate_loaded_bags

__all__ = [
    'BagDetection', 'BagParams', 'BagScene', 'detect_bags',
    'JOINTS', 'at_joint_target', 'split_targets',
    'depth_to_points', 'median_depth', 'quat_from_matrix', 'transform_from_xyz_quat',
    'transform_from_xyz_rpy', 'transform_points',
    'PalletMeasurement', 'PalletParams', 'PalletTracker', 'measure_pallet',
    'estimate_loaded_bags',
]
