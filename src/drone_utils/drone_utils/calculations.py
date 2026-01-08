"""
Common calculation utilities.

Provides distance, angle, and geometric calculations used across nodes.
"""

import math
from typing import Tuple, Optional
from geometry_msgs.msg import Pose, PoseStamped, Point

from drone_utils.transforms import quaternion_to_yaw


def calculate_3d_distance(
    p1: Point,
    p2: Point
) -> float:
    """
    Calculate 3D Euclidean distance between two points.
    
    Args:
        p1: First point
        p2: Second point
        
    Returns:
        Distance in meters
    """
    dx = p2.x - p1.x
    dy = p2.y - p1.y
    dz = p2.z - p1.z
    return math.sqrt(dx*dx + dy*dy + dz*dz)


def calculate_2d_distance(
    p1: Point,
    p2: Point
) -> float:
    """
    Calculate 2D (XY plane) distance between two points.
    
    Args:
        p1: First point
        p2: Second point
        
    Returns:
        Distance in meters (ignoring Z)
    """
    dx = p2.x - p1.x
    dy = p2.y - p1.y
    return math.sqrt(dx*dx + dy*dy)


def calculate_yaw_to_target(
    current_position: Point,
    target_position: Point,
    degrees: bool = False
) -> float:
    """
    Calculate the yaw angle from current position to target.
    
    Args:
        current_position: Current position point
        target_position: Target position point
        degrees: If True, return degrees; else radians
        
    Returns:
        Yaw angle to face the target
    """
    dx = target_position.x - current_position.x
    dy = target_position.y - current_position.y
    yaw = math.atan2(dy, dx)
    
    if degrees:
        return math.degrees(yaw)
    return yaw


def calculate_yaw_error(
    current_yaw: float,
    target_yaw: float,
    degrees: bool = False
) -> float:
    """
    Calculate the shortest angular difference between two yaw angles.
    
    Args:
        current_yaw: Current yaw angle
        target_yaw: Target yaw angle
        degrees: If True, angles are in degrees; else radians
        
    Returns:
        Signed angular difference (positive = turn left)
    """
    error = target_yaw - current_yaw
    
    if degrees:
        while error > 180.0:
            error -= 360.0
        while error < -180.0:
            error += 360.0
    else:
        while error > math.pi:
            error -= 2.0 * math.pi
        while error < -math.pi:
            error += 2.0 * math.pi
    
    return error


def project_point_forward(
    position: Point,
    yaw: float,
    distance: float
) -> Point:
    """
    Project a point forward in the direction of the given yaw.
    
    Args:
        position: Starting position
        yaw: Direction in radians
        distance: Distance to project
        
    Returns:
        New point at the projected location
    """
    new_point = Point()
    new_point.x = position.x + distance * math.cos(yaw)
    new_point.y = position.y + distance * math.sin(yaw)
    new_point.z = position.z
    return new_point


def clamp(value: float, min_val: float, max_val: float) -> float:
    """
    Clamp a value to a range.
    
    Args:
        value: Value to clamp
        min_val: Minimum allowed value
        max_val: Maximum allowed value
        
    Returns:
        Clamped value
    """
    return max(min_val, min(max_val, value))


def interpolate_velocity(
    distance: float,
    danger_distance: float,
    warning_distance: float,
    min_velocity: float,
    max_velocity: float
) -> float:
    """
    Calculate velocity based on distance to obstacle.
    
    Implements a linear velocity profile:
    - distance < danger_distance: 0 (stop)
    - danger_distance <= distance < warning_distance: interpolate
    - distance >= warning_distance: max_velocity
    
    Args:
        distance: Distance to nearest obstacle
        danger_distance: Distance at which to stop
        warning_distance: Distance at which to start slowing
        min_velocity: Minimum non-zero velocity
        max_velocity: Maximum velocity
        
    Returns:
        Safe velocity in m/s
    """
    if distance < danger_distance:
        return 0.0
    elif distance < warning_distance:
        # Linear interpolation
        scale = (distance - danger_distance) / (warning_distance - danger_distance)
        return min_velocity + scale * (max_velocity - min_velocity)
    else:
        return max_velocity
