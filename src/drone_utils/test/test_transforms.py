"""
Unit tests for drone_utils.transforms module.
"""

import pytest
import math
from geometry_msgs.msg import Quaternion, Pose

from drone_utils.transforms import (
    quaternion_to_yaw,
    quaternion_to_yaw_degrees,
    yaw_to_quaternion,
    yaw_degrees_to_quaternion,
    normalize_angle,
    get_yaw_from_pose,
    quaternion_to_euler,
)


class TestQuaternionToYaw:
    """Tests for quaternion_to_yaw function."""
    
    def test_identity_quaternion_returns_zero(self):
        """Identity quaternion (no rotation) should return 0 yaw."""
        q = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        assert math.isclose(quaternion_to_yaw(q), 0.0, abs_tol=1e-6)
    
    def test_90_degree_yaw(self):
        """90 degree yaw rotation."""
        q = Quaternion(x=0.0, y=0.0, z=0.7071068, w=0.7071068)
        assert math.isclose(quaternion_to_yaw(q), math.pi / 2, abs_tol=1e-4)
    
    def test_180_degree_yaw(self):
        """180 degree yaw rotation."""
        q = Quaternion(x=0.0, y=0.0, z=1.0, w=0.0)
        assert math.isclose(abs(quaternion_to_yaw(q)), math.pi, abs_tol=1e-4)
    
    def test_negative_90_degree_yaw(self):
        """-90 degree yaw rotation."""
        q = Quaternion(x=0.0, y=0.0, z=-0.7071068, w=0.7071068)
        assert math.isclose(quaternion_to_yaw(q), -math.pi / 2, abs_tol=1e-4)


class TestQuaternionToYawDegrees:
    """Tests for quaternion_to_yaw_degrees function."""
    
    def test_90_degrees(self):
        """90 degree yaw in degrees."""
        q = Quaternion(x=0.0, y=0.0, z=0.7071068, w=0.7071068)
        assert math.isclose(quaternion_to_yaw_degrees(q), 90.0, abs_tol=0.1)


class TestYawToQuaternion:
    """Tests for yaw_to_quaternion function."""
    
    def test_zero_yaw(self):
        """Zero yaw should return identity-like quaternion."""
        q = yaw_to_quaternion(0.0)
        assert math.isclose(q.w, 1.0, abs_tol=1e-6)
        assert math.isclose(q.z, 0.0, abs_tol=1e-6)
    
    def test_90_degree_yaw(self):
        """90 degree yaw quaternion."""
        q = yaw_to_quaternion(math.pi / 2)
        assert math.isclose(q.z, 0.7071068, abs_tol=1e-4)
        assert math.isclose(q.w, 0.7071068, abs_tol=1e-4)
    
    def test_roundtrip(self):
        """Converting to quaternion and back should preserve yaw."""
        original_yaw = 1.234
        q = yaw_to_quaternion(original_yaw)
        recovered_yaw = quaternion_to_yaw(q)
        assert math.isclose(recovered_yaw, original_yaw, abs_tol=1e-6)


class TestNormalizeAngle:
    """Tests for normalize_angle function."""
    
    def test_already_normalized(self):
        """Already normalized angle should be unchanged."""
        assert math.isclose(normalize_angle(1.0), 1.0)
    
    def test_normalize_over_pi(self):
        """Angle > pi should wrap to negative."""
        result = normalize_angle(math.pi + 0.5)
        assert result < 0
        assert math.isclose(result, -math.pi + 0.5, abs_tol=1e-6)
    
    def test_normalize_under_minus_pi(self):
        """Angle < -pi should wrap to positive."""
        result = normalize_angle(-math.pi - 0.5)
        assert result > 0
    
    def test_normalize_degrees(self):
        """Normalize angle in degrees."""
        assert math.isclose(normalize_angle(270.0, degrees=True), -90.0)
        assert math.isclose(normalize_angle(-270.0, degrees=True), 90.0)
    
    def test_multiple_wraps(self):
        """Angle that needs multiple wraps."""
        result = normalize_angle(5 * math.pi)
        assert -math.pi <= result <= math.pi


class TestGetYawFromPose:
    """Tests for get_yaw_from_pose function."""
    
    def test_identity_pose(self):
        """Identity pose should have zero yaw."""
        pose = Pose()
        pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        assert math.isclose(get_yaw_from_pose(pose), 0.0, abs_tol=1e-6)
    
    def test_degrees_output(self):
        """Test degrees output option."""
        pose = Pose()
        pose.orientation = Quaternion(x=0.0, y=0.0, z=0.7071068, w=0.7071068)
        result = get_yaw_from_pose(pose, degrees=True)
        assert math.isclose(result, 90.0, abs_tol=0.1)


class TestQuaternionToEuler:
    """Tests for quaternion_to_euler function."""
    
    def test_identity_gives_zeros(self):
        """Identity quaternion should give all zeros."""
        q = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        roll, pitch, yaw = quaternion_to_euler(q)
        assert math.isclose(roll, 0.0, abs_tol=1e-6)
        assert math.isclose(pitch, 0.0, abs_tol=1e-6)
        assert math.isclose(yaw, 0.0, abs_tol=1e-6)
