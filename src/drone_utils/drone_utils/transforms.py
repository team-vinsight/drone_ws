"""
Coordinate transformation utilities.

Provides unified quaternion <-> euler conversions used across all drone nodes.
"""

import math
from typing import Tuple
from geometry_msgs.msg import Quaternion, Pose


def quaternion_to_yaw(q: Quaternion) -> float:
    """
    Extract yaw angle (in radians) from a quaternion.
    
    Assumes ZYX rotation order (yaw-pitch-roll).
    
    Args:
        q: Quaternion message
        
    Returns:
        Yaw angle in radians, range [-pi, pi]
    """
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_to_yaw_degrees(q: Quaternion) -> float:
    """
    Extract yaw angle (in degrees) from a quaternion.
    
    Args:
        q: Quaternion message
        
    Returns:
        Yaw angle in degrees, range [-180, 180]
    """
    return math.degrees(quaternion_to_yaw(q))


def yaw_to_quaternion(yaw: float) -> Quaternion:
    """
    Create a quaternion from a yaw angle.
    
    Assumes rotation only around Z axis (pure yaw).
    
    Args:
        yaw: Yaw angle in radians
        
    Returns:
        Quaternion message with the specified yaw
    """
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def yaw_degrees_to_quaternion(yaw_deg: float) -> Quaternion:
    """
    Create a quaternion from a yaw angle in degrees.
    
    Args:
        yaw_deg: Yaw angle in degrees
        
    Returns:
        Quaternion message with the specified yaw
    """
    return yaw_to_quaternion(math.radians(yaw_deg))


def normalize_angle(angle: float, degrees: bool = False) -> float:
    """
    Normalize an angle to the range [-pi, pi] or [-180, 180].
    
    Args:
        angle: Angle to normalize
        degrees: If True, use degree range [-180, 180]; else radians [-pi, pi]
        
    Returns:
        Normalized angle
    """
    if degrees:
        while angle > 180.0:
            angle -= 360.0
        while angle < -180.0:
            angle += 360.0
    else:
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
    return angle


def get_yaw_from_pose(pose: Pose, degrees: bool = False) -> float:
    """
    Extract yaw angle from a Pose message.
    
    Args:
        pose: Pose message
        degrees: If True, return degrees; else radians
        
    Returns:
        Yaw angle
    """
    yaw = quaternion_to_yaw(pose.orientation)
    if degrees:
        return math.degrees(yaw)
    return yaw


def quaternion_to_euler(q: Quaternion) -> Tuple[float, float, float]:
    """
    Convert quaternion to euler angles (roll, pitch, yaw).
    
    Uses ZYX rotation order.
    
    Args:
        q: Quaternion message
        
    Returns:
        Tuple of (roll, pitch, yaw) in radians
    """
    # Roll (x-axis rotation)
    sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
    cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    
    # Pitch (y-axis rotation)
    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)  # Use 90 degrees if out of range
    else:
        pitch = math.asin(sinp)
    
    # Yaw (z-axis rotation)
    yaw = quaternion_to_yaw(q)
    
    return roll, pitch, yaw
