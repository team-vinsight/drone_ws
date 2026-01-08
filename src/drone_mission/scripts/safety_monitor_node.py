#!/usr/bin/env python3
"""
Safety Monitor Node.

Monitors system health and triggers failsafes.
Checks battery, GPS, odometry, and geofence.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from mavros_msgs.msg import State as MavrosState
import time


class SafetyMonitor(Node):
    def __init__(self):
        super().__init__('safety_monitor')
        
        # Parameters
        self.declare_parameter('low_battery_threshold', 20.0)  # percent
        self.declare_parameter('critical_battery_threshold', 10.0)  # percent
        self.declare_parameter('odom_timeout', 1.0)  # seconds
        self.declare_parameter('geofence_radius', 50.0)  # meters from home
        self.declare_parameter('geofence_height', 30.0)  # meters max altitude
        self.declare_parameter('check_rate', 2.0)  # Hz
        
        self.low_battery = self.get_parameter('low_battery_threshold').value
        self.critical_battery = self.get_parameter('critical_battery_threshold').value
        self.odom_timeout = self.get_parameter('odom_timeout').value
        self.geofence_radius = self.get_parameter('geofence_radius').value
        self.geofence_height = self.get_parameter('geofence_height').value
        self.check_rate = self.get_parameter('check_rate').value
        
        # State
        self.home_position = None
        self.current_pose = None
        self.last_odom_time = None
        self.battery_percent = 0.0  # Fail safe: assume empty until data received
        self.mavros_connected = False
        self.emergency_triggered = False
        self.emergency_triggered = False
        self.last_emergency_reason = None  # Track why emergency was triggered
        self.battery_warning_level = 0  # 0: OK, 1: Low, 2: Critical
        
        # QoS
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=10)
        
        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.battery_sub = self.create_subscription(
            BatteryState, '/mavros/battery', self.battery_callback, qos)
        self.mavros_state_sub = self.create_subscription(
            MavrosState, '/mavros/state', self.mavros_state_callback, qos)
        
        # Publishers
        self.emergency_pub = self.create_publisher(Bool, '/emergency_stop', 10)
        self.warning_pub = self.create_publisher(String, '/safety_warning', 10)
        self.command_pub = self.create_publisher(String, '/drone_command', 10)
        
        # Safety check timer
        period = 1.0 / self.check_rate
        self.check_timer = self.create_timer(period, self.safety_check)
        
        self.get_logger().info('Safety Monitor initialized')
        self.get_logger().info(f'  Low battery: {self.low_battery}%')
        self.get_logger().info(f'  Geofence radius: {self.geofence_radius}m')
    
    def odom_callback(self, msg):
        """Update current pose and timestamp."""
        self.current_pose = msg.pose.pose
        self.last_odom_time = time.time()
        
        # Set home position on first reading
        if self.home_position is None:
            self.home_position = self.current_pose.position
            self.get_logger().info(
                f'Home position set: ({self.home_position.x:.2f}, '
                f'{self.home_position.y:.2f})')
    
    def battery_callback(self, msg):
        """Update battery level."""
        self.battery_percent = msg.percentage * 100.0
    
    def mavros_state_callback(self, msg):
        """Update MAVROS connection status."""
        self.mavros_connected = msg.connected
    
    def safety_check(self):
        """Main safety check loop."""
        warnings = []
        emergency = False
        
        # Check 1: Odometry timeout
        if self.last_odom_time is not None:
            odom_age = time.time() - self.last_odom_time
            if odom_age > self.odom_timeout:
                warnings.append(f'Odometry timeout ({odom_age:.1f}s)')
                emergency = True
        
        # Check 2: Battery level
        current_battery_level = 0
        if self.battery_percent < self.critical_battery:
            current_battery_level = 2
            warnings.append(f'CRITICAL BATTERY: {self.battery_percent:.1f}%')
            emergency = True
            # Force landing if level changed
            if self.battery_warning_level < 2:
                cmd = String()
                cmd.data = 'land'
                self.command_pub.publish(cmd)
                self.get_logger().error('Critical battery! Forcing landing.')
                
        elif self.battery_percent < self.low_battery:
            current_battery_level = 1
            warnings.append(f'Low battery: {self.battery_percent:.1f}%')
            # Return home if level changed
            if self.battery_warning_level < 1:
                cmd = String()
                cmd.data = 'return'
                self.command_pub.publish(cmd)
                self.get_logger().warn('Low battery! Returning home.')
        
        self.battery_warning_level = current_battery_level
        
        # Check 3: Geofence
        if self.current_pose is not None and self.home_position is not None:
            dx = self.current_pose.position.x - self.home_position.x
            dy = self.current_pose.position.y - self.home_position.y
            distance = (dx*dx + dy*dy) ** 0.5
            
            if distance > self.geofence_radius:
                warnings.append(f'GEOFENCE BREACH: {distance:.1f}m from home')
                emergency = True
            
            if self.current_pose.position.z > self.geofence_height:
                warnings.append(f'MAX ALTITUDE: {self.current_pose.position.z:.1f}m')
                emergency = True
        
        # Check 4: MAVROS connection
        if not self.mavros_connected:
            warnings.append('MAVROS disconnected')
            # Don't trigger emergency - might just be starting up
        
        # Publish warnings
        if warnings:
            warning_msg = String()
            warning_msg.data = '; '.join(warnings)
            self.warning_pub.publish(warning_msg)
            
            for w in warnings:
                self.get_logger().warn(w, throttle_duration_sec=5.0)
        
        # Publish emergency stop
        emergency_msg = Bool()
        
        if emergency:
            if not self.emergency_triggered:
                self.get_logger().error(f'EMERGENCY TRIGGERED: {warnings[0] if warnings else "Unknown"}')
                self.emergency_triggered = True
                self.last_emergency_reason = warnings[0] if warnings else "Unknown"
        else:
            # Clear emergency if conditions improved
            if self.emergency_triggered:
                self.get_logger().info(f'Emergency condition cleared (was: {self.last_emergency_reason})')
                self.emergency_triggered = False
                self.last_emergency_reason = None
        
        emergency_msg.data = emergency
        self.emergency_pub.publish(emergency_msg)


def main(args=None):
    rclpy.init(args=args)
    node = SafetyMonitor()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
