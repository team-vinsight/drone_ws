#!/usr/bin/env python3
"""
Local Planner Node with Vector Field Histogram (VFH).

Reactive obstacle avoidance while following the global path.
Uses depth image to detect obstacles and find safe directions.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist, Point
from nav_msgs.msg import Path, Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32
from visualization_msgs.msg import Marker
from cv_bridge import CvBridge
import numpy as np
import math


class LocalPlanner(Node):
    def __init__(self):
        super().__init__('local_planner')
        
        # Parameters
        self.declare_parameter('max_velocity', 0.5)  # m/s
        self.declare_parameter('min_velocity', 0.1)  # m/s
        self.declare_parameter('max_yaw_rate', 0.5)  # rad/s
        self.declare_parameter('lookahead_distance', 1.0)  # meters
        self.declare_parameter('obstacle_threshold', 1.0)  # meters
        self.declare_parameter('safety_distance', 0.5)  # meters
        self.declare_parameter('num_sectors', 36)  # VFH sectors (10 degrees each)
        self.declare_parameter('control_rate', 10.0)  # Hz
        self.declare_parameter('waypoint_tolerance', 0.3)  # meters
        
        self.max_velocity = self.get_parameter('max_velocity').value
        self.min_velocity = self.get_parameter('min_velocity').value
        self.max_yaw_rate = self.get_parameter('max_yaw_rate').value
        self.lookahead_distance = self.get_parameter('lookahead_distance').value
        self.obstacle_threshold = self.get_parameter('obstacle_threshold').value
        self.safety_distance = self.get_parameter('safety_distance').value
        self.num_sectors = self.get_parameter('num_sectors').value
        self.control_rate = self.get_parameter('control_rate').value
        self.waypoint_tolerance = self.get_parameter('waypoint_tolerance').value
        
        # State
        self.current_pose = None
        self.current_velocity = None
        self.global_path = None
        self.current_waypoint_idx = 0
        self.depth_image = None
        self.histogram = np.zeros(self.num_sectors)
        self.is_stuck = False
        self.stuck_counter = 0
        self.last_position = None
        
        self.bridge = CvBridge()
        
        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.path_sub = self.create_subscription(
            Path, '/global_path', self.path_callback, 10)
        self.depth_sub = self.create_subscription(
            Image, '/camera/depth/image_raw', self.depth_callback, 10)
        self.emergency_sub = self.create_subscription(
            Bool, '/emergency_stop', self.emergency_callback, 10)
        
        # Publishers
        self.cmd_pub = self.create_publisher(PoseStamped, '/cmd_position', 10)
        self.velocity_pub = self.create_publisher(Twist, '/cmd_vel_local', 10)
        self.stuck_pub = self.create_publisher(Bool, '/is_stuck', 10)
        self.replan_pub = self.create_publisher(Bool, '/request_replan', 10)
        self.histogram_pub = self.create_publisher(Marker, '/vfh_histogram', 10)
        self.waypoint_reached_pub = self.create_publisher(Bool, '/waypoint_reached', 10)
        
        # Control timer
        self.control_timer = self.create_timer(1.0 / self.control_rate, self.control_loop)
        
        # Stuck detection timer
        self.stuck_timer = self.create_timer(1.0, self.check_stuck)
        
        self.emergency_stop = False
        
        self.get_logger().info('Local Planner (VFH) initialized')
        self.get_logger().info(f'  Max velocity: {self.max_velocity} m/s')
        self.get_logger().info(f'  Safety distance: {self.safety_distance} m')
    
    def odom_callback(self, msg):
        """Update current pose and velocity."""
        self.current_pose = msg.pose.pose
        self.current_velocity = msg.twist.twist
    
    def path_callback(self, msg):
        """Receive new global path."""
        self.global_path = msg.poses
        self.current_waypoint_idx = 0
        self.is_stuck = False
        self.stuck_counter = 0
        self.get_logger().info(f'Received global path with {len(msg.poses)} waypoints')
    
    def depth_callback(self, msg):
        """Process depth image for obstacle detection."""
        try:
            if msg.encoding == '16UC1':
                self.depth_image = self.bridge.imgmsg_to_cv2(msg, '16UC1')
                self.depth_image = self.depth_image.astype(np.float32) / 1000.0
            elif msg.encoding == '32FC1':
                self.depth_image = self.bridge.imgmsg_to_cv2(msg, '32FC1')
            
            # Update VFH histogram
            self.update_histogram()
            
        except Exception as e:
            self.get_logger().error(f'Depth processing error: {e}')
    
    def emergency_callback(self, msg):
        """Handle emergency stop."""
        self.emergency_stop = msg.data
    
    def update_histogram(self):
        """Update Vector Field Histogram from depth image."""
        if self.depth_image is None:
            return
        
        h, w = self.depth_image.shape
        sector_width = w // self.num_sectors
        
        # Camera FOV (approximate for Gemini 2L)
        fov = 70.0  # degrees
        
        self.histogram = np.zeros(self.num_sectors)
        
        for i in range(self.num_sectors):
            x1 = i * sector_width
            x2 = min((i + 1) * sector_width, w)
            
            sector = self.depth_image[:, x1:x2]
            valid = sector[(sector > 0.1) & (sector < 10.0) & np.isfinite(sector)]
            
            if len(valid) > 0:
                # Use minimum distance (closest obstacle)
                min_dist = np.percentile(valid, 10)
                
                # Convert to obstacle density (higher = more obstacles)
                if min_dist < self.obstacle_threshold:
                    self.histogram[i] = 1.0 - (min_dist / self.obstacle_threshold)
                else:
                    self.histogram[i] = 0.0
        
        # Publish histogram visualization
        self.publish_histogram()
    
    def find_best_direction(self, goal_angle: float) -> float:
        """Find best direction using VFH algorithm."""
        # Convert goal angle to sector
        sector_size = 360.0 / self.num_sectors
        
        # Find clear sectors (low obstacle density)
        threshold = 0.3  # Obstacle density threshold
        clear_sectors = self.histogram < threshold
        
        if not np.any(clear_sectors):
            # All directions blocked!
            self.get_logger().warn('All directions blocked!')
            return goal_angle  # Try goal direction anyway
        
        # Find valleys (consecutive clear sectors)
        valleys = []
        start = None
        for i in range(self.num_sectors):
            if clear_sectors[i]:
                if start is None:
                    start = i
            else:
                if start is not None:
                    valleys.append((start, i - 1))
                    start = None
        if start is not None:
            valleys.append((start, self.num_sectors - 1))
        
        # Handle wrap-around
        if len(valleys) >= 2:
            if valleys[0][0] == 0 and valleys[-1][1] == self.num_sectors - 1:
                # Merge first and last valley
                merged = (valleys[-1][0], valleys[0][1] + self.num_sectors)
                valleys = valleys[1:-1] + [merged]
        
        if not valleys:
            return goal_angle
        
        # Find valley closest to goal direction
        # Convert goal angle to sector index
        goal_sector = int((goal_angle + 180) / sector_size) % self.num_sectors
        
        best_valley = None
        best_cost = float('inf')
        
        for start, end in valleys:
            # Valley center
            if end >= self.num_sectors:
                center = ((start + end) / 2) % self.num_sectors
            else:
                center = (start + end) / 2
            
            # Cost = distance from goal
            cost = min(abs(center - goal_sector), 
                      self.num_sectors - abs(center - goal_sector))
            
            if cost < best_cost:
                best_cost = cost
                best_valley = (start, end)
        
        if best_valley is None:
            return goal_angle
        
        # Return center of best valley as angle
        start, end = best_valley
        if end >= self.num_sectors:
            center = ((start + end) / 2) % self.num_sectors
        else:
            center = (start + end) / 2
        
        # Convert sector to angle
        best_angle = (center * sector_size) - 180
        
        return best_angle
    
    def control_loop(self):
        """Main control loop."""
        if self.current_pose is None:
            return
        
        if self.emergency_stop:
            return
        
        if self.global_path is None or len(self.global_path) == 0:
            return
        
        # Get current waypoint
        if self.current_waypoint_idx >= len(self.global_path):
            # Path completed
            reached_msg = Bool()
            reached_msg.data = True
            self.waypoint_reached_pub.publish(reached_msg)
            return
        
        target = self.global_path[self.current_waypoint_idx].pose
        
        # Calculate distance and angle to waypoint
        dx = target.position.x - self.current_pose.position.x
        dy = target.position.y - self.current_pose.position.y
        dz = target.position.z - self.current_pose.position.z
        
        distance_2d = math.sqrt(dx*dx + dy*dy)
        distance_3d = math.sqrt(dx*dx + dy*dy + dz*dz)
        
        # Check if reached waypoint
        if distance_3d < self.waypoint_tolerance:
            self.get_logger().info(f'Reached waypoint {self.current_waypoint_idx + 1}/{len(self.global_path)}')
            self.current_waypoint_idx += 1
            return
        
        # Calculate goal angle in robot frame
        goal_angle_world = math.atan2(dy, dx) * 180 / math.pi
        
        # Get current yaw from quaternion
        q = self.current_pose.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        current_yaw = math.atan2(siny_cosp, cosy_cosp) * 180 / math.pi
        
        # Relative goal angle
        goal_angle_rel = goal_angle_world - current_yaw
        while goal_angle_rel > 180:
            goal_angle_rel -= 360
        while goal_angle_rel < -180:
            goal_angle_rel += 360
        
        # Find best direction using VFH
        best_angle = self.find_best_direction(goal_angle_rel)
        
        # Calculate velocity based on obstacle proximity
        min_obstacle_dist = float('inf')
        if self.histogram is not None:
            # Find minimum distance in forward sectors
            forward_sectors = range(self.num_sectors // 4, 3 * self.num_sectors // 4)
            for i in forward_sectors:
                if self.histogram[i] > 0:
                    dist = self.obstacle_threshold * (1 - self.histogram[i])
                    min_obstacle_dist = min(min_obstacle_dist, dist)
        
        # Scale velocity based on obstacle distance
        if min_obstacle_dist < self.safety_distance:
            velocity = 0.0  # Stop
        elif min_obstacle_dist < self.obstacle_threshold:
            # Linear scaling
            scale = (min_obstacle_dist - self.safety_distance) / (self.obstacle_threshold - self.safety_distance)
            velocity = self.min_velocity + scale * (self.max_velocity - self.min_velocity)
        else:
            velocity = self.max_velocity
        
        # Generate command position
        # Move in best direction at calculated velocity
        best_angle_rad = best_angle * math.pi / 180
        world_angle_rad = (current_yaw + best_angle) * math.pi / 180
        
        step_size = velocity / self.control_rate  # Distance per control step
        
        cmd = PoseStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'odom'
        
        cmd.pose.position.x = self.current_pose.position.x + step_size * math.cos(world_angle_rad)
        cmd.pose.position.y = self.current_pose.position.y + step_size * math.sin(world_angle_rad)
        
        # Altitude control - move toward target altitude
        alt_error = target.position.z - self.current_pose.position.z
        max_alt_step = 0.1  # m per control step
        cmd.pose.position.z = self.current_pose.position.z + np.clip(alt_error, -max_alt_step, max_alt_step)
        
        cmd.pose.orientation = self.current_pose.orientation
        
        self.cmd_pub.publish(cmd)
    
    def check_stuck(self):
        """Check if robot is stuck."""
        if self.current_pose is None:
            return
        
        current_pos = (
            self.current_pose.position.x,
            self.current_pose.position.y,
            self.current_pose.position.z
        )
        
        if self.last_position is not None:
            distance_moved = math.sqrt(
                (current_pos[0] - self.last_position[0])**2 +
                (current_pos[1] - self.last_position[1])**2 +
                (current_pos[2] - self.last_position[2])**2
            )
            
            if distance_moved < 0.05:  # Less than 5cm in 1 second
                self.stuck_counter += 1
            else:
                self.stuck_counter = 0
            
            if self.stuck_counter >= 5:  # Stuck for 5 seconds
                if not self.is_stuck:
                    self.get_logger().warn('Robot appears to be STUCK!')
                    self.is_stuck = True
                    
                    # Request replan
                    replan_msg = Bool()
                    replan_msg.data = True
                    self.replan_pub.publish(replan_msg)
        
        self.last_position = current_pos
        
        # Publish stuck status
        stuck_msg = Bool()
        stuck_msg.data = self.is_stuck
        self.stuck_pub.publish(stuck_msg)
    
    def publish_histogram(self):
        """Publish VFH histogram as visualization marker."""
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = 'camera_color_optical_frame'
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD
        marker.scale.x = 0.02
        
        sector_size = 2 * math.pi / self.num_sectors
        
        for i, density in enumerate(self.histogram):
            angle = i * sector_size - math.pi
            length = 0.5 + density * 0.5  # 0.5 to 1.0 meters
            
            p1 = Point()
            p1.x = 0.0
            p1.y = 0.0
            p1.z = 0.0
            
            p2 = Point()
            p2.x = length * math.cos(angle)
            p2.y = length * math.sin(angle)
            p2.z = 0.0
            
            marker.points.append(p1)
            marker.points.append(p2)
        
        # Color based on obstacle density
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 0.8
        
        self.histogram_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = LocalPlanner()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
