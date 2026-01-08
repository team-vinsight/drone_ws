"""
Unit tests for drone_utils.validators module.
"""

import pytest
import math
from geometry_msgs.msg import Pose, Quaternion, Point
from unittest.mock import MagicMock

from drone_utils.validators import (
    TimestampValidator,
    is_pose_valid,
    is_depth_valid,
    validate_frame_id,
    ODOMETRY_FRAMES,
    CAMERA_FRAMES,
)


class TestIsPoseValid:
    """Tests for is_pose_valid function."""
    
    def test_none_is_invalid(self):
        """None pose should be invalid."""
        assert not is_pose_valid(None)
    
    def test_valid_pose(self):
        """Normal pose should be valid."""
        pose = Pose()
        pose.position = Point(x=1.0, y=2.0, z=3.0)
        pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        assert is_pose_valid(pose)
    
    def test_nan_position_invalid(self):
        """Pose with NaN position should be invalid."""
        pose = Pose()
        pose.position = Point(x=float('nan'), y=2.0, z=3.0)
        pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        assert not is_pose_valid(pose)
    
    def test_inf_position_invalid(self):
        """Pose with infinite position should be invalid."""
        pose = Pose()
        pose.position = Point(x=float('inf'), y=2.0, z=3.0)
        pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        assert not is_pose_valid(pose)
    
    def test_unnormalized_quaternion_invalid(self):
        """Quaternion that's not normalized should be invalid."""
        pose = Pose()
        pose.position = Point(x=1.0, y=2.0, z=3.0)
        pose.orientation = Quaternion(x=0.5, y=0.5, z=0.5, w=0.5)  # Norm = 1.0
        assert is_pose_valid(pose)
        
        pose.orientation = Quaternion(x=1.0, y=1.0, z=1.0, w=1.0)  # Norm = 2.0
        assert not is_pose_valid(pose)


class TestIsDepthValid:
    """Tests for is_depth_valid function."""
    
    def test_valid_depth(self):
        """Normal depth value should be valid."""
        assert is_depth_valid(1.5)
        assert is_depth_valid(5.0)
    
    def test_too_close_invalid(self):
        """Depth below minimum should be invalid."""
        assert not is_depth_valid(0.05)
        assert not is_depth_valid(0.0)
    
    def test_too_far_invalid(self):
        """Depth above maximum should be invalid."""
        assert not is_depth_valid(25.0)
        assert not is_depth_valid(100.0)
    
    def test_nan_invalid(self):
        """NaN depth should be invalid."""
        assert not is_depth_valid(float('nan'))
    
    def test_inf_invalid(self):
        """Infinite depth should be invalid."""
        assert not is_depth_valid(float('inf'))
    
    def test_custom_range(self):
        """Test with custom min/max range."""
        assert is_depth_valid(0.5, min_depth=0.3, max_depth=2.0)
        assert not is_depth_valid(0.2, min_depth=0.3, max_depth=2.0)


class TestValidateFrameId:
    """Tests for validate_frame_id function."""
    
    def test_direct_match(self):
        """Direct frame match should work."""
        assert validate_frame_id('odom', ODOMETRY_FRAMES)
        assert validate_frame_id('map', ODOMETRY_FRAMES)
    
    def test_no_match(self):
        """Non-matching frame should fail."""
        assert not validate_frame_id('invalid_frame', ODOMETRY_FRAMES)
    
    def test_prefixed_frame(self):
        """Prefixed frame should match with prefix stripped."""
        assert validate_frame_id('drone/odom', ODOMETRY_FRAMES)
        assert validate_frame_id('/odom', ODOMETRY_FRAMES)
    
    def test_prefix_disabled(self):
        """Prefixed frame should fail when prefix matching disabled."""
        assert not validate_frame_id('drone/odom', ODOMETRY_FRAMES, allow_prefixed=False)
    
    def test_camera_frames(self):
        """Camera frames should validate correctly."""
        assert validate_frame_id('camera_color_optical_frame', CAMERA_FRAMES)


class TestTimestampValidator:
    """Tests for TimestampValidator class."""
    
    def test_unknown_source_not_fresh(self):
        """Unknown source should not be fresh."""
        mock_clock = MagicMock()
        validator = TimestampValidator(mock_clock)
        assert not validator.is_fresh('unknown_source')
    
    def test_get_age_unknown_source(self):
        """Unknown source should return None age."""
        mock_clock = MagicMock()
        validator = TimestampValidator(mock_clock)
        assert validator.get_age('unknown_source') is None
    
    def test_get_stale_sources(self):
        """Get stale sources should return unregistered sources."""
        mock_clock = MagicMock()
        validator = TimestampValidator(mock_clock)
        
        sources = ['odom', 'depth', 'position']
        stale = validator.get_stale_sources(sources)
        
        assert set(stale) == set(sources)
