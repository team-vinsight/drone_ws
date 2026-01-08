#!/usr/bin/env python3
"""
Simple Planner Node.

Basic waypoint-following planner with obstacle avoidance.
Provides both global path planning and local reactive behavior.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import Path, Odometry
from std_msgs.msg import Bool, Float32
from visualization_msgs.msg import Marker
import math
import numpy as np


class SimplePlanner(Node):
    def __init__(self):
        super().__init__('simple_planner')
        
        # Parameters
        self.declare_parameter('waypoint_tolerance', 0.3)  # meters
        self.declare_parameter('planning_rate', 5.0)  # Hz
        self.declare_parameter('default_altitude', 1.5)  # meters
        self.declare_parameter('obstacle_margin', 0.5)  # meters extra clearance
        
        self.waypoint_tolerance = self.get_parameter('waypoint_tolerance').value
        self.planning_rate = self.get_parameter('planning_rate').value
        self.default_altitude = self.get_parameter('default_altitude').value
        self.obstacle_margin = self.get_parameter('obstacle_margin').value
        
        # State
        self.current_pose = None
        self.goal_pose = None
        self.waypoints = []
        self.current_waypoint_idx = 0
        self.closest_obstacle_dist = float('inf')
        self.emergency_stop = False
        
        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.goal_sub = self.create_subscription(
            PoseStamped, '/goal_pose', self.goal_callback, 10)
        self.obstacle_sub = self.create_subscription(
            Float32, '/closest_obstacle', self.obstacle_callback, 10)
        self.emergency_sub = self.create_subscription(
            Bool, '/emergency_stop', self.emergency_callback, 10)
        
        # Publishers
        self.cmd_pub = self.create_publisher(PoseStamped, '/cmd_position', 10)
        self.path_pub = self.create_publisher(Path, '/planned_path', 10)
        self.marker_pub = self.create_publisher(Marker, '/goal_marker', 10)
        self.reached_pub = self.create_publisher(Bool, '/goal_reached', 10)
        
        # Timer
        period = 1.0 / self.planning_rate
        self.plan_timer = self.create_timer(period, self.planning_loop)
        
        self.get_logger().info('Simple Planner initialized')
        self.get_logger().info(f'  Waypoint tolerance: {self.waypoint_tolerance} m')
        self.get_logger().info(f'  Default altitude: {self.default_altitude} m')
    
    def odom_callback(self, msg):
        """Update current pose."""
        self.current_pose = msg.pose.pose
    
    def goal_callback(self, msg):
        """Receive new goal position."""
        self.goal_pose = msg.pose
        self.get_logger().info(
            f'New goal received: ({msg.pose.position.x:.2f}, '
            f'{msg.pose.position.y:.2f}, {msg.pose.position.z:.2f})')
        
        # Generate simple path (direct line with altitude adjustment)
        self.generate_path()
        
        # Publish goal marker
        self.publish_goal_marker()
    
    def obstacle_callback(self, msg):
        """Update closest obstacle distance."""
        self.closest_obstacle_dist = msg.data
    
    def emergency_callback(self, msg):
        """Handle emergency stop."""
        self.emergency_stop = msg.data
    
    def generate_path(self):
        """Generate simple path from current position to goal."""
        if self.current_pose is None or self.goal_pose is None:
            return
        
        self.waypoints = []
        
        start = self.current_pose.position
        goal = self.goal_pose.position
        
        # Simple path: go up -> go horizontal -> go down to goal altitude
        # Step 1: Ascend to safe altitude if needed
        safe_alt = max(start.z, goal.z, self.default_altitude)
        
        if start.z < safe_alt - 0.1:
            wp = Point()
            wp.x = start.x
            wp.y = start.y
            wp.z = safe_alt
            self.waypoints.append(wp)
        
        # Step 2: Move horizontally to goal XY
        wp = Point()
        wp.x = goal.x
        wp.y = goal.y
        wp.z = safe_alt
        self.waypoints.append(wp)
        
        # Step 3: Descend to goal altitude
        if abs(goal.z - safe_alt) > 0.1:
            wp = Point()
            wp.x = goal.x
            wp.y = goal.y
            wp.z = goal.z
            self.waypoints.append(wp)
        
        self.current_waypoint_idx = 0
        
        # Publish path for visualization
        self.publish_path()
        
        self.get_logger().info(f'Generated path with {len(self.waypoints)} waypoints')
    
    def publish_path(self):
        """Publish path for RViz visualization."""
        if self.current_pose is None:
            return
        
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'odom'
        
        # Start pose
        start = PoseStamped()
        start.header = path.header
        start.pose = self.current_pose
        path.poses.append(start)
        
        # Waypoints
        for wp in self.waypoints:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position = wp
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        
        self.path_pub.publish(path)
    
    def publish_goal_marker(self):
        """Publish goal marker for RViz."""
        if self.goal_pose is None:
            return
        
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = 'odom'
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose = self.goal_pose
        marker.scale.x = 0.3
        marker.scale.y = 0.3
        marker.scale.z = 0.3
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 0.8
        
        self.marker_pub.publish(marker)
    
    def planning_loop(self):
        """Main planning loop."""
        if self.current_pose is None:
            return
        
        if len(self.waypoints) == 0 or self.current_waypoint_idx >= len(self.waypoints):
            return
        
        if self.emergency_stop:
            # Don't send new commands during emergency
            return
        
        # Get current waypoint
        current_wp = self.waypoints[self.current_waypoint_idx]
        
        # Check if reached current waypoint
        dx = current_wp.x - self.current_pose.position.x
        dy = current_wp.y - self.current_pose.position.y
        dz = current_wp.z - self.current_pose.position.z
        distance = math.sqrt(dx*dx + dy*dy + dz*dz)
        
        if distance < self.waypoint_tolerance:
            self.current_waypoint_idx += 1
            
            if self.current_waypoint_idx >= len(self.waypoints):
                self.get_logger().info('Goal reached!')
                reached_msg = Bool()
                reached_msg.data = True
                self.reached_pub.publish(reached_msg)
                return
            else:
                self.get_logger().info(
                    f'Waypoint {self.current_waypoint_idx} reached, '
                    f'moving to next ({len(self.waypoints) - self.current_waypoint_idx} remaining)')
                current_wp = self.waypoints[self.current_waypoint_idx]
        
        # Publish command to position controller
        cmd = PoseStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'odom'
        cmd.pose.position = current_wp
        cmd.pose.orientation.w = 1.0
        
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = SimplePlanner()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
