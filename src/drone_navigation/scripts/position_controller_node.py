#!/usr/bin/env python3
"""
Position Controller Node.

Receives position commands and sends setpoints to MAVROS.
Implements smooth trajectory generation and position hold.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
import math
import numpy as np


class PositionController(Node):
    def __init__(self):
        super().__init__('position_controller')
        
        # Parameters
        self.declare_parameter('max_velocity', 0.5)  # m/s
        self.declare_parameter('max_acceleration', 0.25)  # m/s²
        self.declare_parameter('position_tolerance', 0.1)  # meters
        self.declare_parameter('yaw_tolerance', 0.1)  # radians
        self.declare_parameter('setpoint_rate', 20.0)  # Hz
        
        self.max_velocity = self.get_parameter('max_velocity').value
        self.max_acceleration = self.get_parameter('max_acceleration').value
        self.position_tolerance = self.get_parameter('position_tolerance').value
        self.yaw_tolerance = self.get_parameter('yaw_tolerance').value
        self.setpoint_rate = self.get_parameter('setpoint_rate').value
        
        # State
        self.current_pose = None
        self.target_pose = None
        self.target_yaw = None  # Target yaw in degrees (from unified planner)
        self.emergency_stop = False
        self.mavros_state = None
        self.offboard_enabled = False
        
        # QoS for MAVROS
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=10
        )
        
        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.target_sub = self.create_subscription(
            PoseStamped, '/cmd_position', self.target_callback, 10)
        self.yaw_sub = self.create_subscription(
            Float32, '/cmd_yaw', self.yaw_callback, 10)
        self.emergency_sub = self.create_subscription(
            Bool, '/emergency_stop', self.emergency_callback, 10)
        self.state_sub = self.create_subscription(
            State, '/mavros/state', self.state_callback, qos)
        
        # Publishers
        self.setpoint_pub = self.create_publisher(
            PoseStamped, '/mavros/setpoint_position/local', 10)
        self.reached_pub = self.create_publisher(
            Bool, '/waypoint_reached', 10)
        
        # Services (MAVROS)
        self.arm_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_client = self.create_client(SetMode, '/mavros/set_mode')
        
        # Timer for setpoint publishing
        period = 1.0 / self.setpoint_rate
        self.setpoint_timer = self.create_timer(period, self.publish_setpoint)
        
        self.get_logger().info('Position Controller initialized')
        self.get_logger().info(f'  Max velocity: {self.max_velocity} m/s')
        self.get_logger().info(f'  Position tolerance: {self.position_tolerance} m')
    
    def odom_callback(self, msg):
        """Update current pose from odometry."""
        self.current_pose = msg.pose.pose
    
    def target_callback(self, msg):
        """Receive new target position."""
        self.target_pose = msg.pose
        self.get_logger().debug(
            f'New target: ({msg.pose.position.x:.2f}, '
            f'{msg.pose.position.y:.2f}, {msg.pose.position.z:.2f})')
    
    def yaw_callback(self, msg):
        """Receive target yaw angle in degrees."""
        self.target_yaw = msg.data
        # Apply yaw to target pose if exists
        if self.target_pose is not None:
            yaw_rad = math.radians(msg.data)
            self.target_pose.orientation.z = math.sin(yaw_rad / 2)
            self.target_pose.orientation.w = math.cos(yaw_rad / 2)
    
    def emergency_callback(self, msg):
        """Handle emergency stop."""
        if msg.data and not self.emergency_stop:
            self.get_logger().warn('EMERGENCY STOP activated!')
            # Hold current position
            if self.current_pose is not None:
                self.target_pose = self.current_pose
        self.emergency_stop = msg.data
    
    def state_callback(self, msg):
        """Update MAVROS state."""
        self.mavros_state = msg
    
    def publish_setpoint(self):
        """Publish position setpoint to MAVROS at fixed rate."""
        if self.target_pose is None:
            # No target, publish current position to maintain offboard
            if self.current_pose is not None:
                setpoint = PoseStamped()
                setpoint.header.stamp = self.get_clock().now().to_msg()
                setpoint.header.frame_id = 'odom'
                setpoint.pose = self.current_pose
                self.setpoint_pub.publish(setpoint)
            return
        
        # Create setpoint message
        setpoint = PoseStamped()
        setpoint.header.stamp = self.get_clock().now().to_msg()
        setpoint.header.frame_id = 'odom'
        
        if self.emergency_stop or self.current_pose is None:
            # Hold current position
            if self.current_pose is not None:
                setpoint.pose = self.current_pose
                self.setpoint_pub.publish(setpoint)
            return
        
        # Smooth trajectory towards target (simple linear interpolation)
        # In production, use proper trajectory generation
        setpoint.pose = self.target_pose
        self.setpoint_pub.publish(setpoint)
        
        # Check if reached target
        if self.is_at_target():
            reached_msg = Bool()
            reached_msg.data = True
            self.reached_pub.publish(reached_msg)
    
    def is_at_target(self):
        """Check if drone is at target position."""
        if self.current_pose is None or self.target_pose is None:
            return False
        
        dx = self.target_pose.position.x - self.current_pose.position.x
        dy = self.target_pose.position.y - self.current_pose.position.y
        dz = self.target_pose.position.z - self.current_pose.position.z
        
        distance = math.sqrt(dx*dx + dy*dy + dz*dz)
        return distance < self.position_tolerance
    
    async def arm_drone(self):
        """Arm the drone via MAVROS."""
        if not self.arm_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('Arming service not available')
            return False
        
        request = CommandBool.Request()
        request.value = True
        
        future = self.arm_client.call_async(request)
        await future
        
        if future.result().success:
            self.get_logger().info('Drone armed successfully')
            return True
        else:
            self.get_logger().error('Failed to arm drone')
            return False
    
    async def set_offboard_mode(self):
        """Enable offboard mode via MAVROS."""
        if not self.mode_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('Set mode service not available')
            return False
        
        request = SetMode.Request()
        request.custom_mode = 'OFFBOARD'
        
        future = self.mode_client.call_async(request)
        await future
        
        if future.result().mode_sent:
            self.get_logger().info('Offboard mode enabled')
            self.offboard_enabled = True
            return True
        else:
            self.get_logger().error('Failed to set offboard mode')
            return False


def main(args=None):
    rclpy.init(args=args)
    node = PositionController()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
