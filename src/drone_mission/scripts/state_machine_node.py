#!/usr/bin/env python3
"""
State Machine Node.

Manages drone flight phases: Idle → Armed → Takeoff → Mission → Return → Land.
Handles transitions and MAVROS service calls.
"""

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from std_msgs.msg import Bool, String
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from mavros_msgs.msg import State as MavrosState
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL
from enum import Enum
import time


class DroneState(Enum):
    IDLE = 0
    ARMING = 1
    ARMED = 2
    TAKING_OFF = 3
    HOVERING = 4
    NAVIGATING = 5
    RETURNING = 6
    LANDING = 7
    LANDED = 8
    EMERGENCY = 9


class StateMachine(Node):
    def __init__(self):
        super().__init__('state_machine')
        
        # Parameters
        self.declare_parameter('takeoff_altitude', 1.5)  # meters
        self.declare_parameter('home_position_tolerance', 0.5)  # meters
        self.declare_parameter('landing_altitude', 0.15)  # meters - considered landed
        
        self.takeoff_altitude = self.get_parameter('takeoff_altitude').value
        self.home_tolerance = self.get_parameter('home_position_tolerance').value
        self.landing_altitude = self.get_parameter('landing_altitude').value
        
        # State
        self.state = DroneState.IDLE
        self.mavros_state = None
        self.current_pose = None
        self.home_position = None
        self.emergency_stop = False
        self.goal_reached = False
        
        self.cb_group = ReentrantCallbackGroup()
        
        # Arm sequence state
        self._arm_pending = False
        self._arm_timer = None
        
        # Subscribers
        self.mavros_state_sub = self.create_subscription(
            MavrosState, '/mavros/state', self.mavros_state_callback, 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.emergency_sub = self.create_subscription(
            Bool, '/emergency_stop', self.emergency_callback, 10)
        self.goal_reached_sub = self.create_subscription(
            Bool, '/goal_reached', self.goal_reached_callback, 10)
        self.command_sub = self.create_subscription(
            String, '/drone_command', self.command_callback, 10)
        
        # Publishers
        self.state_pub = self.create_publisher(String, '/drone_state', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.cmd_pub = self.create_publisher(PoseStamped, '/cmd_position', 10)
        
        # Service clients
        self.arm_client = self.create_client(
            CommandBool, '/mavros/cmd/arming', callback_group=self.cb_group)
        self.mode_client = self.create_client(
            SetMode, '/mavros/set_mode', callback_group=self.cb_group)
        self.takeoff_client = self.create_client(
            CommandTOL, '/mavros/cmd/takeoff', callback_group=self.cb_group)
        self.land_client = self.create_client(
            CommandTOL, '/mavros/cmd/land', callback_group=self.cb_group)
        
        # State machine timer
        self.state_timer = self.create_timer(0.1, self.state_machine_loop)
        
        # Setpoint publishing timer (required for offboard mode)
        self.setpoint_timer = self.create_timer(0.05, self.publish_setpoint)
        
        self.get_logger().info('State Machine initialized')
        self.get_logger().info(f'  Takeoff altitude: {self.takeoff_altitude} m')
    
    def mavros_state_callback(self, msg):
        """Update MAVROS state."""
        self.mavros_state = msg
    
    def odom_callback(self, msg):
        """Update current pose."""
        self.current_pose = msg.pose.pose
        
        # Save home position on first valid reading
        if self.home_position is None and self.current_pose is not None:
            self.home_position = PoseStamped()
            self.home_position.pose = self.current_pose
            self.get_logger().info(
                f'Home position set: ({self.current_pose.position.x:.2f}, '
                f'{self.current_pose.position.y:.2f}, {self.current_pose.position.z:.2f})')
    
    def emergency_callback(self, msg):
        """Handle emergency stop."""
        if msg.data and not self.emergency_stop:
            self.get_logger().error('EMERGENCY STOP - Entering emergency state')
            self.state = DroneState.EMERGENCY
        self.emergency_stop = msg.data
    
    def goal_reached_callback(self, msg):
        """Handle goal reached notification."""
        if msg.data:
            self.goal_reached = True
    
    def command_callback(self, msg):
        """Handle high-level commands."""
        command = msg.data.lower().strip()
        
        if command == 'arm':
            self.request_arm()
        elif command == 'disarm':
            self.request_disarm()
        elif command == 'takeoff':
            self.request_takeoff()
        elif command == 'land':
            self.request_land()
        elif command == 'return' or command == 'rth':
            self.request_return_home()
        else:
            self.get_logger().warn(f'Unknown command: {command}')
    
    def publish_setpoint(self):
        """Publish setpoint at high rate for offboard mode."""
        if self.current_pose is None:
            return
        
        if self.state in [DroneState.IDLE, DroneState.ARMING, DroneState.LANDING, DroneState.LANDED]:
            return
        
        # Publish current position as setpoint to maintain offboard
        cmd = PoseStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'odom'
        cmd.pose = self.current_pose
        
        if self.state == DroneState.TAKING_OFF:
            cmd.pose.position.z = self.takeoff_altitude
        
        self.cmd_pub.publish(cmd)
    
    def state_machine_loop(self):
        """Main state machine loop."""
        # Publish current state
        state_msg = String()
        state_msg.data = self.state.name
        self.state_pub.publish(state_msg)
        
        # State transitions
        if self.state == DroneState.IDLE:
            pass  # Wait for arm command
        
        elif self.state == DroneState.ARMING:
            if self.mavros_state and self.mavros_state.armed:
                self.get_logger().info('Armed successfully')
                self.state = DroneState.ARMED
        
        elif self.state == DroneState.ARMED:
            pass  # Wait for takeoff command
        
        elif self.state == DroneState.TAKING_OFF:
            if self.current_pose and self.current_pose.position.z >= self.takeoff_altitude - 0.1:
                self.get_logger().info('Takeoff complete, hovering')
                self.state = DroneState.HOVERING
        
        elif self.state == DroneState.HOVERING:
            pass  # Wait for navigation goal
        
        elif self.state == DroneState.NAVIGATING:
            if self.goal_reached:
                self.goal_reached = False
                self.get_logger().info('Navigation complete')
                self.state = DroneState.HOVERING
        
        elif self.state == DroneState.RETURNING:
            if self.is_at_home():
                self.get_logger().info('Returned home, landing')
                self.state = DroneState.LANDING
                self.request_land()
        
        elif self.state == DroneState.LANDING:
            if self.current_pose and self.current_pose.position.z < self.landing_altitude:
                self.get_logger().info('Landed')
                self.state = DroneState.LANDED
                self.request_disarm()
        
        elif self.state == DroneState.LANDED:
            if self.mavros_state and not self.mavros_state.armed:
                self.state = DroneState.IDLE
        
        elif self.state == DroneState.EMERGENCY:
            # Stay in emergency until manually reset
            if not self.emergency_stop:
                self.get_logger().info('Emergency cleared, returning to hover')
                self.state = DroneState.HOVERING
    
    def is_at_home(self):
        """Check if drone is near home position."""
        if self.current_pose is None or self.home_position is None:
            return False
        
        dx = self.home_position.pose.position.x - self.current_pose.position.x
        dy = self.home_position.pose.position.y - self.current_pose.position.y
        distance = (dx*dx + dy*dy) ** 0.5
        return distance < self.home_tolerance
    
    def request_arm(self):
        """Request arming."""
        if self.state != DroneState.IDLE:
            self.get_logger().warn(f'Cannot arm in state {self.state.name}')
            return
        
        self.state = DroneState.ARMING
        self.get_logger().info('Arming...')
        
        # Set offboard mode first
        self.call_set_mode('OFFBOARD')
        
        # Schedule arm command after delay (non-blocking)
        self._arm_pending = True
        if self._arm_timer is not None:
            self._arm_timer.cancel()
        self._arm_timer = self.create_timer(0.5, self._complete_arm_sequence)
    
    def _complete_arm_sequence(self):
        """Complete the arm sequence after mode switch delay."""
        if self._arm_timer is not None:
            self._arm_timer.cancel()
            self._arm_timer = None
        
        if self._arm_pending:
            self._arm_pending = False
            self.call_arm(True)
    
    def request_disarm(self):
        """Request disarming."""
        self.call_arm(False)
    
    def request_takeoff(self):
        """Request takeoff."""
        if self.state != DroneState.ARMED:
            self.get_logger().warn(f'Cannot takeoff in state {self.state.name}')
            return
        
        self.state = DroneState.TAKING_OFF
        self.get_logger().info(f'Taking off to {self.takeoff_altitude}m...')
    
    def request_land(self):
        """Request landing."""
        self.state = DroneState.LANDING
        self.get_logger().info('Landing...')
    
    def request_return_home(self):
        """Request return to home."""
        if self.home_position is None:
            self.get_logger().error('Home position not set!')
            return
        
        self.state = DroneState.RETURNING
        self.get_logger().info('Returning home...')
        
        # Publish home as goal
        self.goal_pub.publish(self.home_position)
    
    def call_arm(self, arm: bool):
        """Call arm service."""
        if not self.arm_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('Arm service not available')
            return
        
        request = CommandBool.Request()
        request.value = arm
        self.arm_client.call_async(request)
    
    def call_set_mode(self, mode: str):
        """Call set_mode service."""
        if not self.mode_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('Set mode service not available')
            return
        
        request = SetMode.Request()
        request.custom_mode = mode
        self.mode_client.call_async(request)


def main(args=None):
    rclpy.init(args=args)
    node = StateMachine()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
