"""
drone_utils - Shared utilities for the S500 drone navigation system.

Provides centralized implementations for:
- Coordinate transforms (quaternion <-> euler)
- Timestamp and data validation
- Common calculations (distance, angles)
- Type definitions
"""

from drone_utils.transforms import (
    quaternion_to_yaw,
    yaw_to_quaternion,
    normalize_angle,
    get_yaw_from_pose,
)

from drone_utils.validators import (
    TimestampValidator,
    is_pose_valid,
    is_depth_valid,
    validate_frame_id,
)

from drone_utils.calculations import (
    calculate_3d_distance,
    calculate_2d_distance,
    calculate_yaw_to_target,
)

__all__ = [
    # Transforms
    'quaternion_to_yaw',
    'yaw_to_quaternion',
    'normalize_angle',
    'get_yaw_from_pose',
    # Validators
    'TimestampValidator',
    'is_pose_valid',
    'is_depth_valid',
    'validate_frame_id',
    # Calculations
    'calculate_3d_distance',
    'calculate_2d_distance',
    'calculate_yaw_to_target',
]
