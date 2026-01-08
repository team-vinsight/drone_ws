#!/usr/bin/env python3
"""
Unified Planner Node.

Implements Look-Then-Move navigation for forward-facing camera drone.
Uses state machine: ROTATE → CHECK → MOVE → (AVOID if needed)

Integrates with:
- AI detection for dynamic obstacle awareness
- Depth image for collision checking
- Global path from navigation stack
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist, Point
from nav_msgs.msg import Path, Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32, String
from visualization_msgs.msg import Marker, MarkerArray
from cv_bridge import CvBridge
import numpy as np
import math
import time
from enum import Enum
from typing import Optional, Tuple


class PlannerState(Enum):
    IDLE = 0
    ROTATING_TO_WAYPOINT = 1
    CHECKING_PATH = 2
    MOVING_FORWARD = 3
    AVOIDING_OBSTACLE = 4
    WAITING_FOR_CLEAR = 5
    RECOVERY = 6
    ROTATING_TO_AVOID = 7


class UnifiedPlanner(Node):
    def __init__(self):
        super().__init__('unified_planner')
        
        # Parameters
        self.declare_parameter('max_velocity', 0.5)  # m/s
        self.declare_parameter('min_velocity', 0.1)  # m/s
        self.declare_parameter('yaw_tolerance', 10.0)  # degrees
        self.declare_parameter('yaw_rate', 0.3)  # rad/s
        self.declare_parameter('waypoint_tolerance', 0.5)  # meters
        self.declare_parameter('danger_distance', 1.0)  # meters
        self.declare_parameter('warning_distance', 2.0)  # meters
        self.declare_parameter('check_duration', 0.5)  # seconds to check path
        self.declare_parameter('control_rate', 10.0)  # Hz
        self.declare_parameter('odom_timeout', 1.0)  # seconds - max age of odom data
        self.declare_parameter('depth_timeout', 0.5)  # seconds - max age of depth data
        
        self.max_velocity = self.get_parameter('max_velocity').value
        self.min_velocity = self.get_parameter('min_velocity').value
        self.yaw_tolerance = self.get_parameter('yaw_tolerance').value
        self.yaw_rate = self.get_parameter('yaw_rate').value
        self.waypoint_tolerance = self.get_parameter('waypoint_tolerance').value
        self.danger_distance = self.get_parameter('danger_distance').value
        self.warning_distance = self.get_parameter('warning_distance').value
        self.check_duration = self.get_parameter('check_duration').value
        self.control_rate = self.get_parameter('control_rate').value
        self.odom_timeout = self.get_parameter('odom_timeout').value
        self.depth_timeout = self.get_parameter('depth_timeout').value
        
        # State
        self.state = PlannerState.IDLE
        self.current_pose: Optional[PoseStamped] = None
        self.global_path: Optional[Path] = None
        self.current_waypoint_idx = 0
        self.depth_image = None
        self.threat_level = 0.0
        self.obstacle_danger = False
        self.emergency_stop = False
        self.collision_emergency = False  # Separate flag for collision monitor
        
        # Timestamp tracking for staleness checks
        self.odom_timestamp = None
        self.depth_timestamp = None
        
        # Timing
        self.check_start_time = None
        self.avoid_start_time = None
        self.target_avoid_yaw = 0.0
        
        self.bridge = CvBridge()
        
        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.path_sub = self.create_subscription(
            Path, '/global_path', self.path_callback, 10)
        self.goal_sub = self.create_subscription(
            PoseStamped, '/goal_pose', self.goal_callback, 10)
        self.depth_sub = self.create_subscription(
            Image, '/camera/depth/image_raw', self.depth_callback, 10)
        self.threat_sub = self.create_subscription(
            Float32, '/threat_level', self.threat_callback, 10)
        self.danger_sub = self.create_subscription(
            Bool, '/obstacle_danger', self.danger_callback, 10)
        self.emergency_sub = self.create_subscription(
            Bool, '/emergency_stop', self.emergency_callback, 10)
        # Also subscribe to collision_emergency from collision_monitor
        self.collision_emergency_sub = self.create_subscription(
            Bool, '/collision_emergency', self.collision_emergency_callback, 10)
        
        # Publishers
        self.cmd_position_pub = self.create_publisher(
            PoseStamped, '/cmd_position', 10)
        self.cmd_yaw_pub = self.create_publisher(
            Float32, '/cmd_yaw', 10)
        self.state_pub = self.create_publisher(
            String, '/planner_state', 10)
        self.marker_pub = self.create_publisher(
            MarkerArray, '/planner_markers', 10)
        self.request_replan_pub = self.create_publisher(
            Bool, '/request_replan', 10)
        self.stuck_pub = self.create_publisher(
            Bool, '/is_stuck', 10)
        
        # Subscribe to recovery completion
        self.recovery_complete_sub = self.create_subscription(
            Bool, '/recovery_complete', self.recovery_complete_callback, 10)
        
        # Control timer
        self.control_timer = self.create_timer(
            1.0 / self.control_rate, self.control_loop)
        
        self.get_logger().info('Unified Planner initialized')
        self.get_logger().info(f'  Max velocity: {self.max_velocity} m/s')
        self.get_logger().info(f'  Danger distance: {self.danger_distance} m')
        self.get_logger().info(f'  Yaw tolerance: {self.yaw_tolerance}°')
    
    # ========== CALLBACKS ==========
    
    def odom_callback(self, msg):
        """Update current pose."""
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose = msg.pose.pose
        self.current_pose = pose
        self.odom_timestamp = time.time()
    
    def path_callback(self, msg):
        """Receive global path."""
        self.global_path = msg
        self.current_waypoint_idx = 0
        self.state = PlannerState.ROTATING_TO_WAYPOINT
        self.get_logger().info(f'Received path with {len(msg.poses)} waypoints')
    
    def goal_callback(self, msg):
        """Receive single goal (create simple path)."""
        # Create simple path to goal
        path = Path()
        path.header = msg.header
        path.poses = [msg]
        self.global_path = path
        self.current_waypoint_idx = 0
        self.state = PlannerState.ROTATING_TO_WAYPOINT
        self.get_logger().info(f'Received goal at ({msg.pose.position.x:.2f}, '
                               f'{msg.pose.position.y:.2f}, {msg.pose.position.z:.2f})')
    
    def depth_callback(self, msg):
        """Process depth image."""
        try:
            if msg.encoding == '16UC1':
                self.depth_image = self.bridge.imgmsg_to_cv2(msg, '16UC1')
                self.depth_image = self.depth_image.astype(np.float32) / 1000.0
            elif msg.encoding == '32FC1':
                self.depth_image = self.bridge.imgmsg_to_cv2(msg, '32FC1')
            self.depth_timestamp = time.time()
        except Exception as e:
            self.get_logger().error(f'Depth error: {e}')
    
    def threat_callback(self, msg):
        """Receive AI threat level."""
        self.threat_level = msg.data
    
    def danger_callback(self, msg):
        """Receive obstacle danger flag."""
        self.obstacle_danger = msg.data
    
    def emergency_callback(self, msg):
        """Handle emergency stop from safety_monitor."""
        self.emergency_stop = msg.data
        if msg.data:
            self.state = PlannerState.IDLE
    
    def collision_emergency_callback(self, msg):
        """Handle collision emergency from collision_monitor."""
        self.collision_emergency = msg.data
        if msg.data:
            self.state = PlannerState.IDLE
    
    def recovery_complete_callback(self, msg):
        """Handle recovery completion from recovery_behaviors."""
        if msg.data:
            # Recovery succeeded, re-attempt navigation
            self.get_logger().info('Recovery complete, resuming navigation')
            if self.global_path is not None:
                self.state = PlannerState.ROTATING_TO_WAYPOINT
        else:
            # Recovery failed, stay idle
            self.get_logger().warn('Recovery failed, staying idle')
    
    # ========== HELPERS ==========
    
    def get_current_yaw(self) -> float:
        """Get current yaw in degrees."""
        if self.current_pose is None:
            return 0.0
        q = self.current_pose.pose.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y**2 + q.z**2)
        return math.degrees(math.atan2(siny_cosp, cosy_cosp))
    
    def get_yaw_to_target(self, target: PoseStamped) -> float:
        """Get yaw angle (degrees) to face target."""
        if self.current_pose is None:
            return 0.0
        dx = target.pose.position.x - self.current_pose.pose.position.x
        dy = target.pose.position.y - self.current_pose.pose.position.y
        return math.degrees(math.atan2(dy, dx))
    
    def get_distance_to_target(self, target: PoseStamped) -> float:
        """Get 3D distance to target."""
        if self.current_pose is None:
            return float('inf')
        dx = target.pose.position.x - self.current_pose.pose.position.x
        dy = target.pose.position.y - self.current_pose.pose.position.y
        dz = target.pose.position.z - self.current_pose.pose.position.z
        return math.sqrt(dx**2 + dy**2 + dz**2)
    
    def normalize_angle(self, angle: float) -> float:
        """Normalize angle to [-180, 180]."""
        while angle > 180:
            angle -= 360
        while angle < -180:
            angle += 360
        return angle
    
    def check_forward_clear(self) -> Tuple[bool, float]:
        """Check if forward path is clear using depth."""
        if self.depth_image is None:
            return True, float('inf')
        
        h, w = self.depth_image.shape
        
        # Center region (forward direction)
        center = self.depth_image[h//4:3*h//4, w//3:2*w//3]
        valid = center[(center > 0.2) & (center < 10.0) & np.isfinite(center)]
        
        if len(valid) == 0:
            return True, float('inf')
        
        min_dist = float(np.percentile(valid, 10))
        is_clear = min_dist > self.danger_distance
        
        return is_clear, min_dist
    
    def calculate_velocity(self, distance: float) -> float:
        """Calculate safe velocity based on distance."""
        # Also consider AI threat level
        threat_factor = max(0.0, 1.0 - self.threat_level)
        
        if distance < self.danger_distance or self.obstacle_danger:
            return 0.0
        elif distance < self.warning_distance:
            scale = (distance - self.danger_distance) / (self.warning_distance - self.danger_distance)
            return self.min_velocity + scale * (self.max_velocity - self.min_velocity) * threat_factor
        else:
            return self.max_velocity * threat_factor
    
    def get_current_waypoint(self) -> Optional[PoseStamped]:
        """Get current target waypoint."""
        if self.global_path is None:
            return None
        if self.current_waypoint_idx >= len(self.global_path.poses):
            return None
        return self.global_path.poses[self.current_waypoint_idx]
    
    # ========== STATE MACHINE ==========
    
    def control_loop(self):
        """Main state machine control loop."""
        # Check odometry staleness
        if self.odom_timestamp is not None:
            odom_age = time.time() - self.odom_timestamp
            if odom_age > self.odom_timeout:
                self.get_logger().warn(
                    f'Odometry stale ({odom_age:.2f}s) - holding position',
                    throttle_duration_sec=2.0)
                self.state = PlannerState.IDLE
                self.publish_state()
                return
        
        if self.current_pose is None:
            return
        
        # Merge emergency sources - any emergency stops the drone
        if self.emergency_stop or self.collision_emergency:
            self.state = PlannerState.IDLE
            self.publish_state()
            return
        
        # State machine
        if self.state == PlannerState.IDLE:
            pass  # Wait for path
        
        elif self.state == PlannerState.ROTATING_TO_WAYPOINT:
            self.handle_rotating()
        
        elif self.state == PlannerState.CHECKING_PATH:
            self.handle_checking()
        
        elif self.state == PlannerState.MOVING_FORWARD:
            self.handle_moving()
        
        elif self.state == PlannerState.AVOIDING_OBSTACLE:
            self.handle_avoiding()
        
        elif self.state == PlannerState.WAITING_FOR_CLEAR:
            self.handle_waiting()
        
        elif self.state == PlannerState.RECOVERY:

            self.handle_recovery()
            
        elif self.state == PlannerState.ROTATING_TO_AVOID:
            self.handle_rotating_to_avoid()
        
        self.publish_state()
        self.publish_markers()
    
    def handle_rotating(self):
        """Rotate to face waypoint."""
        waypoint = self.get_current_waypoint()
        if waypoint is None:
            self.state = PlannerState.IDLE
            return
        
        target_yaw = self.get_yaw_to_target(waypoint)
        current_yaw = self.get_current_yaw()
        yaw_error = self.normalize_angle(target_yaw - current_yaw)
        
        if abs(yaw_error) < self.yaw_tolerance:
            # Aligned, start checking path
            self.check_start_time = self.get_clock().now()
            self.state = PlannerState.CHECKING_PATH
            self.get_logger().info('Aligned with waypoint, checking path')
            return
        
        # Publish yaw command
        yaw_msg = Float32()
        yaw_msg.data = float(target_yaw)
        self.cmd_yaw_pub.publish(yaw_msg)
        
        # Also publish position (hover in place while rotating)
        cmd = PoseStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'odom'
        cmd.pose.position = self.current_pose.pose.position
        
        # Set target orientation
        target_yaw_rad = math.radians(target_yaw)
        cmd.pose.orientation.z = math.sin(target_yaw_rad / 2)
        cmd.pose.orientation.w = math.cos(target_yaw_rad / 2)
        
        self.cmd_position_pub.publish(cmd)
    
    def handle_checking(self):
        """Check if forward path is clear."""
        # Wait for check duration
        elapsed = (self.get_clock().now() - self.check_start_time).nanoseconds / 1e9
        if elapsed < self.check_duration:
            return
        
        is_clear, distance = self.check_forward_clear()
        
        if is_clear and not self.obstacle_danger:
            self.state = PlannerState.MOVING_FORWARD
            self.get_logger().info(f'Path clear ({distance:.1f}m), moving forward')
        else:
            self.state = PlannerState.AVOIDING_OBSTACLE
            self.avoid_start_time = self.get_clock().now()
            self.get_logger().warn(f'Path blocked ({distance:.1f}m), avoiding')
    
    def handle_moving(self):
        """Move toward waypoint."""
        waypoint = self.get_current_waypoint()
        if waypoint is None:
            self.state = PlannerState.IDLE
            return
        
        # Check if reached
        distance = self.get_distance_to_target(waypoint)
        if distance < self.waypoint_tolerance:
            self.current_waypoint_idx += 1
            if self.current_waypoint_idx >= len(self.global_path.poses):
                self.get_logger().info('Path complete!')
                self.state = PlannerState.IDLE
            else:
                self.get_logger().info(f'Waypoint {self.current_waypoint_idx} reached, rotating to next')
                self.state = PlannerState.ROTATING_TO_WAYPOINT
            return
        
        # Check for obstacles
        is_clear, obs_distance = self.check_forward_clear()
        if not is_clear or self.obstacle_danger:
            self.get_logger().warn('Obstacle detected while moving!')
            self.state = PlannerState.AVOIDING_OBSTACLE
            self.avoid_start_time = self.get_clock().now()
            return
        
        # Calculate velocity
        velocity = self.calculate_velocity(obs_distance)
        
        if velocity < 0.01:
            # Stop, obstacle too close
            self.state = PlannerState.WAITING_FOR_CLEAR
            return
        
        # Move forward in current direction
        current_yaw = self.get_current_yaw()
        yaw_rad = math.radians(current_yaw)
        
        step = velocity / self.control_rate
        
        cmd = PoseStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'odom'
        
        cmd.pose.position.x = self.current_pose.pose.position.x + step * math.cos(yaw_rad)
        cmd.pose.position.y = self.current_pose.pose.position.y + step * math.sin(yaw_rad)
        
        # Altitude toward waypoint
        alt_error = waypoint.pose.position.z - self.current_pose.pose.position.z
        max_alt_step = 0.1
        cmd.pose.position.z = self.current_pose.pose.position.z + np.clip(alt_error, -max_alt_step, max_alt_step)
        
        cmd.pose.orientation = self.current_pose.pose.orientation
        
        self.cmd_position_pub.publish(cmd)
    
    def handle_avoiding(self):
        """Find alternate direction to avoid obstacle."""
        # Try to find clear direction in depth image
        if self.depth_image is None:
            self.state = PlannerState.WAITING_FOR_CLEAR
            return
        
        h, w = self.depth_image.shape
        
        # Check left, center, right sectors
        sectors = {
            'left': self.depth_image[:, :w//3],
            'center': self.depth_image[:, w//3:2*w//3],
            'right': self.depth_image[:, 2*w//3:]
        }
        
        best_sector = None
        best_dist = 0
        
        for name, sector in sectors.items():
            valid = sector[(sector > 0.2) & (sector < 10.0) & np.isfinite(sector)]
            if len(valid) > 0:
                min_dist = float(np.percentile(valid, 10))
                if min_dist > best_dist:
                    best_dist = min_dist
                    best_sector = name
        
        if best_dist < self.danger_distance:
            # All directions blocked, request replan or recovery
            elapsed = (self.get_clock().now() - self.avoid_start_time).nanoseconds / 1e9
            if elapsed > 5.0:
                self.get_logger().warn('Cannot find clear path, requesting replan')
                replan_msg = Bool()
                replan_msg.data = True
                self.request_replan_pub.publish(replan_msg)
                self.state = PlannerState.RECOVERY
            return
        
        # Rotate toward clear sector
        current_yaw = self.get_current_yaw()
        if best_sector == 'left':
            self.target_avoid_yaw = current_yaw + 30  # Turn left
        elif best_sector == 'right':
            self.target_avoid_yaw = current_yaw - 30  # Turn right
        else:
            # Center clear, go back to checking
            self.check_start_time = self.get_clock().now()
            self.state = PlannerState.CHECKING_PATH
            return
        
        # Switch to rotation state
        self.state = PlannerState.ROTATING_TO_AVOID
        
    def handle_rotating_to_avoid(self):
        """Rotate to avoided angle."""
        current_yaw = self.get_current_yaw()
        yaw_error = self.normalize_angle(self.target_avoid_yaw - current_yaw)
        
        if abs(yaw_error) < self.yaw_tolerance:
            # Aligned, start checking path
            self.check_start_time = self.get_clock().now()
            self.state = PlannerState.CHECKING_PATH
            self.get_logger().info('Aligned after avoidance, checking path')
            return
        
        # Publish yaw command
        yaw_msg = Float32()
        yaw_msg.data = float(self.target_avoid_yaw)
        self.cmd_yaw_pub.publish(yaw_msg)
        
        # Hover in place
        if self.current_pose is not None:
            cmd = PoseStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.header.frame_id = 'odom'
            cmd.pose.position = self.current_pose.pose.position
            
            # Target orientation
            target_rad = math.radians(self.target_avoid_yaw)
            cmd.pose.orientation.z = math.sin(target_rad / 2)
            cmd.pose.orientation.w = math.cos(target_rad / 2)
            
            self.cmd_position_pub.publish(cmd)
    
    def handle_waiting(self):
        """Wait for obstacle to clear."""
        is_clear, distance = self.check_forward_clear()
        
        if is_clear and not self.obstacle_danger:
            self.get_logger().info('Obstacle cleared, resuming')
            self.state = PlannerState.MOVING_FORWARD
    
    def handle_recovery(self):
        """Request recovery behaviors."""
        # Signal that we're stuck
        stuck_msg = Bool()
        stuck_msg.data = True
        self.stuck_pub.publish(stuck_msg)
        self.get_logger().info('Requested recovery from recovery_behaviors node')
    
    def publish_state(self):
        """Publish current state."""
        msg = String()
        msg.data = self.state.name
        self.state_pub.publish(msg)
    
    def publish_markers(self):
        """Publish visualization markers."""
        markers = MarkerArray()
        
        # Current waypoint
        waypoint = self.get_current_waypoint()
        if waypoint is not None:
            m = Marker()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'odom'
            m.ns = 'target'
            m.id = 0
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose = waypoint.pose
            m.scale.x = m.scale.y = m.scale.z = 0.3
            m.color.r = 1.0
            m.color.g = 0.5
            m.color.a = 0.8
            markers.markers.append(m)
        
        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = UnifiedPlanner()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
