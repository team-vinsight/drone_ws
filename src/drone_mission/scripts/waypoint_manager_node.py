#!/usr/bin/env python3
"""
Waypoint Manager Node.

Manages waypoint queue for drone missions.
Provides services to add, clear, and execute waypoints.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import Bool, String
from nav_msgs.msg import Path
from drone_interfaces.msg import Waypoint, MissionStatus
from drone_interfaces.srv import AddWaypoint, ExecuteMission
import math


class WaypointManager(Node):
    def __init__(self):
        super().__init__('waypoint_manager')
        
        # Parameters
        self.declare_parameter('default_altitude', 1.5)
        self.declare_parameter('default_speed', 0.5)
        self.declare_parameter('waypoint_tolerance', 0.3)
        
        self.default_altitude = self.get_parameter('default_altitude').value
        self.default_speed = self.get_parameter('default_speed').value
        self.waypoint_tolerance = self.get_parameter('waypoint_tolerance').value
        
        # State
        self.waypoints = []
        self.current_index = 0
        self.mission_active = False
        self.mission_paused = False
        self.current_pose = None
        
        # Subscribers
        self.pose_sub = self.create_subscription(
            PoseStamped, '/mavros/local_position/pose', self.pose_callback, 10)
        self.goal_reached_sub = self.create_subscription(
            Bool, '/goal_reached', self.goal_reached_callback, 10)
        
        # Publishers
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.path_pub = self.create_publisher(Path, '/mission_path', 10)
        self.status_pub = self.create_publisher(MissionStatus, '/mission_status', 10)
        self.command_pub = self.create_publisher(String, '/drone_command', 10)
        
        # Services
        self.add_waypoint_srv = self.create_service(
            AddWaypoint, '/add_waypoint', self.add_waypoint_callback)
        self.execute_mission_srv = self.create_service(
            ExecuteMission, '/execute_mission', self.execute_mission_callback)
        
        # Status publishing timer
        self.status_timer = self.create_timer(0.5, self.publish_status)
        
        self.get_logger().info('Waypoint Manager initialized')
    
    def pose_callback(self, msg):
        """Update current pose."""
        self.current_pose = msg.pose
    
    def goal_reached_callback(self, msg):
        """Handle goal reached - move to next waypoint."""
        if not msg.data or not self.mission_active or self.mission_paused:
            return
        
        self.get_logger().info(f'Waypoint {self.current_index + 1}/{len(self.waypoints)} reached')
        
        # Check if waypoint has hold time
        if self.current_index < len(self.waypoints):
            wp = self.waypoints[self.current_index]
            if wp.hold_time > 0:
                self.get_logger().info(f'Holding for {wp.hold_time}s')
                # In a real implementation, use a timer here
        
        # Move to next waypoint
        self.current_index += 1
        
        if self.current_index >= len(self.waypoints):
            self.get_logger().info('Mission completed!')
            self.mission_active = False
        else:
            self.send_next_waypoint()
    
    def add_waypoint_callback(self, request, response):
        """Service callback to add a waypoint."""
        wp = request.waypoint
        
        # Validate waypoint
        if wp.waypoint_type == Waypoint.TAKEOFF:
            if len(self.waypoints) > 0:
                response.success = False
                response.message = 'Takeoff must be first waypoint'
                return response
        
        self.waypoints.append(wp)
        index = len(self.waypoints) - 1
        
        self.get_logger().info(
            f'Added waypoint {index}: ({wp.position.x:.2f}, '
            f'{wp.position.y:.2f}, {wp.position.z:.2f})')
        
        # Publish updated path
        self.publish_path()
        
        response.success = True
        response.message = f'Waypoint added at index {index}'
        response.waypoint_index = index
        return response
    
    def execute_mission_callback(self, request, response):
        """Service callback to control mission execution."""
        if request.command == ExecuteMission.Request.COMMAND_START:
            if len(self.waypoints) == 0:
                response.success = False
                response.message = 'No waypoints defined'
                return response
            
            self.current_index = 0
            self.mission_active = True
            self.mission_paused = False
            
            # Send takeoff command if first waypoint is takeoff
            if self.waypoints[0].waypoint_type == Waypoint.TAKEOFF:
                cmd = String()
                cmd.data = 'arm'
                self.command_pub.publish(cmd)
                
                # Wait a bit then takeoff
                import time
                time.sleep(1.0)
                cmd.data = 'takeoff'
                self.command_pub.publish(cmd)
                
                self.current_index = 1
            
            # Start navigation
            if self.current_index < len(self.waypoints):
                self.send_next_waypoint()
            
            response.success = True
            response.message = 'Mission started'
        
        elif request.command == ExecuteMission.Request.COMMAND_PAUSE:
            self.mission_paused = True
            response.success = True
            response.message = 'Mission paused'
        
        elif request.command == ExecuteMission.Request.COMMAND_RESUME:
            if self.mission_active:
                self.mission_paused = False
                self.send_next_waypoint()
                response.success = True
                response.message = 'Mission resumed'
            else:
                response.success = False
                response.message = 'No active mission to resume'
        
        elif request.command == ExecuteMission.Request.COMMAND_ABORT:
            self.mission_active = False
            self.mission_paused = False
            cmd = String()
            cmd.data = 'return'
            self.command_pub.publish(cmd)
            response.success = True
            response.message = 'Mission aborted, returning home'
        
        elif request.command == ExecuteMission.Request.COMMAND_CLEAR:
            self.waypoints = []
            self.current_index = 0
            self.mission_active = False
            self.mission_paused = False
            response.success = True
            response.message = 'Waypoints cleared'
        
        return response
    
    def send_next_waypoint(self):
        """Send the next waypoint as goal."""
        if self.current_index >= len(self.waypoints):
            return
        
        wp = self.waypoints[self.current_index]
        
        goal = PoseStamped()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = 'odom'
        goal.pose.position = wp.position
        goal.pose.orientation.w = 1.0
        
        # Apply yaw if specified
        if not math.isnan(wp.yaw):
            # Convert yaw to quaternion (simplified)
            goal.pose.orientation.z = math.sin(wp.yaw / 2.0)
            goal.pose.orientation.w = math.cos(wp.yaw / 2.0)
        
        self.goal_pub.publish(goal)
        self.get_logger().info(
            f'Navigating to waypoint {self.current_index + 1}/{len(self.waypoints)}')
    
    def publish_path(self):
        """Publish mission path for visualization."""
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'odom'
        
        for wp in self.waypoints:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position = wp.position
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        
        self.path_pub.publish(path)
    
    def publish_status(self):
        """Publish mission status."""
        status = MissionStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        
        if not self.mission_active:
            if len(self.waypoints) == 0:
                status.status = MissionStatus.IDLE
            else:
                status.status = MissionStatus.COMPLETED
        elif self.mission_paused:
            status.status = MissionStatus.PAUSED
        else:
            status.status = MissionStatus.EXECUTING
        
        status.current_waypoint_index = self.current_index
        status.total_waypoints = len(self.waypoints)
        
        # Calculate distance to current waypoint
        if self.current_pose is not None and self.current_index < len(self.waypoints):
            wp = self.waypoints[self.current_index]
            dx = wp.position.x - self.current_pose.position.x
            dy = wp.position.y - self.current_pose.position.y
            dz = wp.position.z - self.current_pose.position.z
            status.distance_to_waypoint = math.sqrt(dx*dx + dy*dy + dz*dz)
            
            status.current_target.header = status.header
            status.current_target.pose.position = wp.position
        
        self.status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = WaypointManager()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
