#!/usr/bin/env python3
"""
Recovery Behaviors Node.

Handles stuck situations with various recovery strategies:
1. Back up and try again
2. Rotate to find clear path
3. Ascend to avoid obstacles
4. Return to last known good position
5. Request operator intervention
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
import math
import numpy as np
from enum import Enum
from collections import deque


class RecoveryState(Enum):
    IDLE = 0
    BACKING_UP = 1
    ROTATING = 2
    ASCENDING = 3
    RETURNING_TO_SAFE = 4
    WAITING_FOR_OPERATOR = 5


class RecoveryBehaviors(Node):
    def __init__(self):
        super().__init__('recovery_behaviors')
        
        # Parameters
        self.declare_parameter('backup_distance', 0.5)  # meters
        self.declare_parameter('backup_speed', 0.2)  # m/s
        self.declare_parameter('rotate_speed', 0.3)  # rad/s
        self.declare_parameter('ascend_height', 0.5)  # meters
        self.declare_parameter('recovery_timeout', 10.0)  # seconds per behavior
        self.declare_parameter('max_recovery_attempts', 3)
        self.declare_parameter('safe_position_history', 10)  # number of positions to remember
        
        self.backup_distance = self.get_parameter('backup_distance').value
        self.backup_speed = self.get_parameter('backup_speed').value
        self.rotate_speed = self.get_parameter('rotate_speed').value
        self.ascend_height = self.get_parameter('ascend_height').value
        self.recovery_timeout = self.get_parameter('recovery_timeout').value
        self.max_attempts = self.get_parameter('max_recovery_attempts').value
        self.history_size = self.get_parameter('safe_position_history').value
        
        # State
        self.current_pose = None
        self.recovery_state = RecoveryState.IDLE
        self.recovery_start_time = None
        self.recovery_start_pose = None
        self.recovery_attempts = 0
        self.safe_positions = deque(maxlen=self.history_size)
        self.last_safe_check_time = None
        self.is_stuck = False
        
        # Recovery sequence
        self.recovery_behaviors = [
            self.behavior_backup,
            self.behavior_rotate,
            self.behavior_ascend,
            self.behavior_return_to_safe,
        ]
        self.current_behavior_idx = 0
        
        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.stuck_sub = self.create_subscription(
            Bool, '/is_stuck', self.stuck_callback, 10)
        self.path_valid_sub = self.create_subscription(
            Bool, '/path_valid', self.path_valid_callback, 10)
        
        # Publishers
        self.cmd_pub = self.create_publisher(PoseStamped, '/cmd_position', 10)
        self.status_pub = self.create_publisher(String, '/recovery_status', 10)
        self.replan_pub = self.create_publisher(Bool, '/request_replan', 10)
        self.recovery_complete_pub = self.create_publisher(Bool, '/recovery_complete', 10)
        
        # Timer for recovery execution
        self.recovery_timer = self.create_timer(0.1, self.recovery_loop)
        
        # Timer for recording safe positions
        self.safe_pos_timer = self.create_timer(2.0, self.record_safe_position)
        
        self.get_logger().info('Recovery Behaviors initialized')
        self.get_logger().info(f'  Backup distance: {self.backup_distance}m')
        self.get_logger().info(f'  Max attempts: {self.max_attempts}')
    
    def odom_callback(self, msg):
        """Update current pose."""
        self.current_pose = msg.pose.pose
    
    def stuck_callback(self, msg):
        """Handle stuck notification."""
        if msg.data and not self.is_stuck:
            self.is_stuck = True
            self.start_recovery()
        elif not msg.data:
            self.is_stuck = False
    
    def path_valid_callback(self, msg):
        """Handle path validity updates."""
        if not msg.data and not self.is_stuck:
            # Path became invalid, start recovery
            self.get_logger().warn('Path invalid, starting recovery')
            self.start_recovery()
    
    def record_safe_position(self):
        """Periodically record safe positions when not stuck."""
        if self.current_pose is None:
            return
        
        if self.recovery_state != RecoveryState.IDLE:
            return
        
        if self.is_stuck:
            return
        
        # Record current position as safe
        safe_pos = (
            self.current_pose.position.x,
            self.current_pose.position.y,
            self.current_pose.position.z
        )
        
        # Only add if significantly different from last recorded
        if len(self.safe_positions) == 0:
            self.safe_positions.append(safe_pos)
        else:
            last = self.safe_positions[-1]
            dist = math.sqrt(
                (safe_pos[0] - last[0])**2 +
                (safe_pos[1] - last[1])**2 +
                (safe_pos[2] - last[2])**2
            )
            if dist > 0.3:  # At least 30cm away
                self.safe_positions.append(safe_pos)
    
    def start_recovery(self):
        """Start recovery sequence."""
        if self.recovery_state != RecoveryState.IDLE:
            return  # Already recovering
        
        self.get_logger().info('Starting recovery sequence')
        self.recovery_attempts = 0
        self.current_behavior_idx = 0
        self.start_next_behavior()
    
    def start_next_behavior(self):
        """Start the next recovery behavior in sequence."""
        if self.current_behavior_idx >= len(self.recovery_behaviors):
            # All behaviors tried
            self.recovery_attempts += 1
            
            if self.recovery_attempts >= self.max_attempts:
                # Maximum attempts reached
                self.get_logger().error('Max recovery attempts reached. Waiting for operator.')
                self.recovery_state = RecoveryState.WAITING_FOR_OPERATOR
                self.publish_status('WAITING_FOR_OPERATOR')
                return
            
            # Reset and try again
            self.current_behavior_idx = 0
            self.get_logger().info(f'Recovery attempt {self.recovery_attempts + 1}/{self.max_attempts}')
        
        # Start current behavior
        behavior = self.recovery_behaviors[self.current_behavior_idx]
        self.recovery_start_time = self.get_clock().now()
        self.recovery_start_pose = self.current_pose
        
        behavior_name = behavior.__name__.replace('behavior_', '').upper()
        self.get_logger().info(f'Starting recovery behavior: {behavior_name}')
        self.publish_status(f'RECOVERING: {behavior_name}')
    
    def recovery_loop(self):
        """Main recovery execution loop."""
        if self.recovery_state == RecoveryState.IDLE:
            return
        
        if self.recovery_state == RecoveryState.WAITING_FOR_OPERATOR:
            return
        
        # Check timeout
        elapsed = (self.get_clock().now() - self.recovery_start_time).nanoseconds / 1e9
        if elapsed > self.recovery_timeout:
            self.get_logger().warn('Recovery behavior timed out')
            self.current_behavior_idx += 1
            self.start_next_behavior()
            return
        
        # Execute current behavior
        if self.current_behavior_idx < len(self.recovery_behaviors):
            behavior = self.recovery_behaviors[self.current_behavior_idx]
            success = behavior()
            
            if success:
                self.get_logger().info('Recovery behavior succeeded!')
                self.finish_recovery(True)
    
    def behavior_backup(self) -> bool:
        """Back up slowly."""
        self.recovery_state = RecoveryState.BACKING_UP
        
        if self.current_pose is None or self.recovery_start_pose is None:
            return False
        
        # Calculate distance moved
        dx = self.current_pose.position.x - self.recovery_start_pose.position.x
        dy = self.current_pose.position.y - self.recovery_start_pose.position.y
        dist_moved = math.sqrt(dx*dx + dy*dy)
        
        if dist_moved >= self.backup_distance:
            # Backup complete, try replanning
            replan_msg = Bool()
            replan_msg.data = True
            self.replan_pub.publish(replan_msg)
            
            # Move to next behavior
            self.current_behavior_idx += 1
            self.start_next_behavior()
            return False
        
        # Generate backup command
        q = self.recovery_start_pose.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        
        cmd = PoseStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'odom'
        
        # Move backward
        step = self.backup_speed * 0.1  # Per control step
        cmd.pose.position.x = self.current_pose.position.x - step * math.cos(yaw)
        cmd.pose.position.y = self.current_pose.position.y - step * math.sin(yaw)
        cmd.pose.position.z = self.current_pose.position.z
        cmd.pose.orientation = self.current_pose.orientation
        
        self.cmd_pub.publish(cmd)
        return False
    
    def behavior_rotate(self) -> bool:
        """Rotate to find clear path."""
        self.recovery_state = RecoveryState.ROTATING
        
        if self.current_pose is None or self.recovery_start_pose is None:
            return False
        
        # Calculate how much we've rotated
        q_start = self.recovery_start_pose.orientation
        q_now = self.current_pose.orientation
        
        def get_yaw(q):
            siny_cosp = 2 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
            return math.atan2(siny_cosp, cosy_cosp)
        
        start_yaw = get_yaw(q_start)
        current_yaw = get_yaw(q_now)
        
        rotation_done = abs(current_yaw - start_yaw)
        if rotation_done > math.pi:
            rotation_done = 2 * math.pi - rotation_done
        
        if rotation_done >= math.pi:  # Rotated 180 degrees
            # Rotation complete, try replanning
            replan_msg = Bool()
            replan_msg.data = True
            self.replan_pub.publish(replan_msg)
            
            self.current_behavior_idx += 1
            self.start_next_behavior()
            return False
        
        # Generate rotation command (rotate in place)
        new_yaw = current_yaw + self.rotate_speed * 0.1
        
        cmd = PoseStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'odom'
        cmd.pose.position = self.current_pose.position
        
        # Convert yaw to quaternion
        cmd.pose.orientation.z = math.sin(new_yaw / 2)
        cmd.pose.orientation.w = math.cos(new_yaw / 2)
        
        self.cmd_pub.publish(cmd)
        return False
    
    def behavior_ascend(self) -> bool:
        """Ascend to avoid obstacles."""
        self.recovery_state = RecoveryState.ASCENDING
        
        if self.current_pose is None or self.recovery_start_pose is None:
            return False
        
        height_gained = self.current_pose.position.z - self.recovery_start_pose.position.z
        
        if height_gained >= self.ascend_height:
            # Ascent complete, try replanning
            replan_msg = Bool()
            replan_msg.data = True
            self.replan_pub.publish(replan_msg)
            
            self.current_behavior_idx += 1
            self.start_next_behavior()
            return False
        
        # Generate ascend command
        cmd = PoseStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'odom'
        cmd.pose.position.x = self.current_pose.position.x
        cmd.pose.position.y = self.current_pose.position.y
        cmd.pose.position.z = self.current_pose.position.z + 0.05  # 5cm per step
        cmd.pose.orientation = self.current_pose.orientation
        
        self.cmd_pub.publish(cmd)
        return False
    
    def behavior_return_to_safe(self) -> bool:
        """Return to last known safe position."""
        self.recovery_state = RecoveryState.RETURNING_TO_SAFE
        
        if len(self.safe_positions) == 0:
            self.get_logger().warn('No safe positions recorded')
            self.current_behavior_idx += 1
            self.start_next_behavior()
            return False
        
        # Get last safe position
        safe_pos = self.safe_positions[-1]
        
        if self.current_pose is None:
            return False
        
        # Calculate distance to safe position
        dx = safe_pos[0] - self.current_pose.position.x
        dy = safe_pos[1] - self.current_pose.position.y
        dz = safe_pos[2] - self.current_pose.position.z
        distance = math.sqrt(dx*dx + dy*dy + dz*dz)
        
        if distance < 0.3:
            # Reached safe position, try replanning
            replan_msg = Bool()
            replan_msg.data = True
            self.replan_pub.publish(replan_msg)
            
            # Pop this safe position (it might not be safe anymore)
            if len(self.safe_positions) > 1:
                self.safe_positions.pop()
            
            self.current_behavior_idx += 1
            self.start_next_behavior()
            return False
        
        # Navigate toward safe position
        cmd = PoseStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'odom'
        
        # Move slowly toward safe position
        step = 0.05  # 5cm per step
        direction = np.array([dx, dy, dz])
        direction = direction / np.linalg.norm(direction) * step
        
        cmd.pose.position.x = self.current_pose.position.x + direction[0]
        cmd.pose.position.y = self.current_pose.position.y + direction[1]
        cmd.pose.position.z = self.current_pose.position.z + direction[2]
        cmd.pose.orientation = self.current_pose.orientation
        
        self.cmd_pub.publish(cmd)
        return False
    
    def finish_recovery(self, success: bool):
        """Finish recovery and return to normal operation."""
        self.recovery_state = RecoveryState.IDLE
        self.is_stuck = False
        
        if success:
            self.get_logger().info('Recovery completed successfully')
            self.publish_status('RECOVERY_SUCCESS')
        else:
            self.get_logger().warn('Recovery failed')
            self.publish_status('RECOVERY_FAILED')
        
        # Notify completion
        complete_msg = Bool()
        complete_msg.data = success
        self.recovery_complete_pub.publish(complete_msg)
    
    def publish_status(self, status: str):
        """Publish recovery status."""
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = RecoveryBehaviors()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
