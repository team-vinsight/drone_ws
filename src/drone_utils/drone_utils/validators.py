"""
Data validation utilities.

Provides timestamp validation, frame ID checks, and data integrity verification.
"""

from typing import Optional, Set, List
from rclpy.time import Time
from rclpy.clock import Clock
from geometry_msgs.msg import Pose
import numpy as np


class TimestampValidator:
    """
    Validates message timestamps for staleness.
    
    Tracks multiple data sources and provides methods to check if data is fresh.
    """
    
    def __init__(self, clock: Clock, default_timeout: float = 1.0):
        """
        Initialize the validator.
        
        Args:
            clock: ROS clock to use for time comparisons
            default_timeout: Default timeout in seconds for staleness checks
        """
        self._clock = clock
        self._default_timeout = default_timeout
        self._last_timestamps: dict[str, Time] = {}
    
    def update(self, source: str, timestamp: Optional[Time] = None) -> None:
        """
        Update the last-seen timestamp for a data source.
        
        Args:
            source: Name of the data source (e.g., 'odom', 'depth')
            timestamp: Timestamp to record; if None, uses current time
        """
        if timestamp is None:
            timestamp = self._clock.now()
        self._last_timestamps[source] = timestamp
    
    def is_fresh(self, source: str, timeout: Optional[float] = None) -> bool:
        """
        Check if a data source has recent data.
        
        Args:
            source: Name of the data source
            timeout: Timeout in seconds; uses default if None
            
        Returns:
            True if data is fresh, False if stale or never received
        """
        if source not in self._last_timestamps:
            return False
        
        if timeout is None:
            timeout = self._default_timeout
        
        age = self.get_age(source)
        return age is not None and age < timeout
    
    def get_age(self, source: str) -> Optional[float]:
        """
        Get the age of the last data from a source.
        
        Args:
            source: Name of the data source
            
        Returns:
            Age in seconds, or None if never received
        """
        if source not in self._last_timestamps:
            return None
        
        now = self._clock.now()
        duration = now - self._last_timestamps[source]
        return duration.nanoseconds / 1e9
    
    def are_all_fresh(self, sources: List[str], timeout: Optional[float] = None) -> bool:
        """
        Check if all specified data sources are fresh.
        
        Args:
            sources: List of source names to check
            timeout: Timeout in seconds for each source
            
        Returns:
            True if all sources are fresh
        """
        return all(self.is_fresh(source, timeout) for source in sources)
    
    def get_stale_sources(self, sources: List[str], timeout: Optional[float] = None) -> List[str]:
        """
        Get list of stale data sources.
        
        Args:
            sources: List of source names to check
            timeout: Timeout in seconds
            
        Returns:
            List of source names that are stale
        """
        return [s for s in sources if not self.is_fresh(s, timeout)]


def is_pose_valid(pose: Optional[Pose]) -> bool:
    """
    Check if a Pose message contains valid data.
    
    Args:
        pose: Pose message to validate
        
    Returns:
        True if pose is valid (not None, no NaN/Inf values)
    """
    if pose is None:
        return False
    
    # Check position
    pos = pose.position
    if not all(np.isfinite([pos.x, pos.y, pos.z])):
        return False
    
    # Check orientation
    ori = pose.orientation
    if not all(np.isfinite([ori.x, ori.y, ori.z, ori.w])):
        return False
    
    # Check quaternion normalization (should be close to 1)
    norm = np.sqrt(ori.x**2 + ori.y**2 + ori.z**2 + ori.w**2)
    if not (0.99 < norm < 1.01):
        return False
    
    return True


def is_depth_valid(depth: float, min_depth: float = 0.1, max_depth: float = 20.0) -> bool:
    """
    Check if a depth value is valid.
    
    Args:
        depth: Depth value in meters
        min_depth: Minimum valid depth
        max_depth: Maximum valid depth
        
    Returns:
        True if depth is valid (finite and within range)
    """
    if not np.isfinite(depth):
        return False
    return min_depth < depth < max_depth


def validate_frame_id(
    frame_id: str,
    expected_frames: Set[str],
    allow_prefixed: bool = True
) -> bool:
    """
    Validate that a frame ID is acceptable.
    
    Args:
        frame_id: The frame ID to validate
        expected_frames: Set of acceptable frame IDs
        allow_prefixed: If True, also accept frames with tf_prefix (e.g., 'drone/odom')
        
    Returns:
        True if frame ID is valid
    """
    # Direct match
    if frame_id in expected_frames:
        return True
    
    # Check with tf_prefix removed
    if allow_prefixed:
        # Handle frames like 'drone/odom' or '/odom'
        stripped = frame_id.lstrip('/').split('/')[-1]
        if stripped in expected_frames:
            return True
    
    return False


# Common frame ID sets for validation
ODOMETRY_FRAMES = {'odom', 'odom_frame', 'world', 'map'}
CAMERA_FRAMES = {
    'camera_color_optical_frame',
    'camera_depth_optical_frame',
    'camera_link',
    'camera_frame'
}
BODY_FRAMES = {'base_link', 'base_footprint', 'body'}
