#!/usr/bin/env python3
"""
Collision Monitor Node.

Monitors depth data and OctoMap to detect imminent collisions.
Publishes emergency stop signals when obstacles are too close.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import Bool, Float32
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import numpy as np
from cv_bridge import CvBridge
import time


class CollisionMonitor(Node):
    def __init__(self):
        super().__init__('collision_monitor')
        
        # Parameters
        self.declare_parameter('min_distance', 0.5)  # meters - emergency stop
        self.declare_parameter('warning_distance', 1.5)  # meters - slow down
        self.declare_parameter('check_rate', 10.0)  # Hz
        self.declare_parameter('fov_horizontal', 1.22)  # radians (~70 degrees)
        self.declare_parameter('fov_vertical', 0.87)  # radians (~50 degrees)
        self.declare_parameter('depth_timeout', 0.5)  # seconds - max age of depth data
        
        self.min_distance = self.get_parameter('min_distance').value
        self.warning_distance = self.get_parameter('warning_distance').value
        self.check_rate = self.get_parameter('check_rate').value
        
        # State
        self.latest_depth = None
        self.depth_timestamp = None  # Track when depth was received
        self.closest_obstacle = float('inf')
        self.emergency_active = False
        self.current_pose = None
        
        # Parameters
        self.depth_timeout = self.get_parameter('depth_timeout').value
        
        self.bridge = CvBridge()
        
        # Subscribers
        self.depth_sub = self.create_subscription(
            Image, '/camera/depth/image_raw', self.depth_callback, 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        
        # Publishers
        # NOTE: This publishes to /collision_emergency, NOT /emergency_stop
        # The unified_planner subscribes to both and merges them
        self.emergency_pub = self.create_publisher(Bool, '/collision_emergency', 10)
        self.distance_pub = self.create_publisher(Float32, '/closest_obstacle', 10)
        self.safe_direction_pub = self.create_publisher(
            PoseStamped, '/safe_direction', 10)
        
        # Timer for collision checking
        period = 1.0 / self.check_rate
        self.check_timer = self.create_timer(period, self.check_collision)
        
        self.get_logger().info('Collision Monitor initialized')
        self.get_logger().info(f'  Emergency stop distance: {self.min_distance} m')
        self.get_logger().info(f'  Warning distance: {self.warning_distance} m')
    
    def depth_callback(self, msg):
        """Store latest depth image."""
        try:
            # Convert to numpy array (assuming 16UC1 or 32FC1)
            if msg.encoding == '16UC1':
                self.latest_depth = self.bridge.imgmsg_to_cv2(msg, '16UC1')
                self.latest_depth = self.latest_depth.astype(np.float32) / 1000.0  # mm to m
                self.depth_timestamp = time.time()
            elif msg.encoding == '32FC1':
                self.latest_depth = self.bridge.imgmsg_to_cv2(msg, '32FC1')
                self.depth_timestamp = time.time()
            else:
                self.get_logger().warn(f'Unknown depth encoding: {msg.encoding}')
        except Exception as e:
            self.get_logger().error(f'Failed to process depth: {e}')
    
    def odom_callback(self, msg):
        """Update current pose."""
        self.current_pose = msg.pose.pose
    
    def check_collision(self):
        """Analyze depth image for obstacles."""
        if self.latest_depth is None:
            return
        
        # Check depth data freshness
        if self.depth_timestamp is not None:
            depth_age = time.time() - self.depth_timestamp
            if depth_age > self.depth_timeout:
                # Depth data is stale - trigger emergency for safety
                self.get_logger().warn(
                    f'Depth data stale ({depth_age:.2f}s) - triggering collision emergency',
                    throttle_duration_sec=2.0)
                emergency_msg = Bool()
                emergency_msg.data = True
                self.emergency_pub.publish(emergency_msg)
                return
        
        # Get central region of depth image (forward-facing)
        h, w = self.latest_depth.shape
        roi_x1 = int(w * 0.25)
        roi_x2 = int(w * 0.75)
        roi_y1 = int(h * 0.25)
        roi_y2 = int(h * 0.75)
        
        roi = self.latest_depth[roi_y1:roi_y2, roi_x1:roi_x2]
        
        # Filter out invalid readings (0, NaN, inf)
        valid_depths = roi[(roi > 0.1) & (roi < 10.0) & np.isfinite(roi)]
        
        if len(valid_depths) == 0:
            self.closest_obstacle = float('inf')
        else:
            # Use percentile to be robust to noise
            self.closest_obstacle = np.percentile(valid_depths, 5)
        
        # Publish closest obstacle distance
        dist_msg = Float32()
        dist_msg.data = float(self.closest_obstacle)
        self.distance_pub.publish(dist_msg)
        
        # Check for emergency
        emergency_msg = Bool()
        
        if self.closest_obstacle < self.min_distance:
            if not self.emergency_active:
                self.get_logger().warn(
                    f'OBSTACLE TOO CLOSE! Distance: {self.closest_obstacle:.2f}m - EMERGENCY STOP')
                self.emergency_active = True
            emergency_msg.data = True
        else:
            if self.emergency_active and self.closest_obstacle > self.min_distance + 0.2:
                self.get_logger().info('Obstacle cleared, resuming')
                self.emergency_active = False
            emergency_msg.data = False
        
        self.emergency_pub.publish(emergency_msg)
        
        # Log warning if in warning zone
        if self.warning_distance > self.closest_obstacle > self.min_distance:
            self.get_logger().info(
                f'Warning: Obstacle at {self.closest_obstacle:.2f}m', 
                throttle_duration_sec=1.0)
    
    def find_safe_direction(self):
        """Analyze depth to find safest direction to move."""
        if self.latest_depth is None:
            return None
        
        h, w = self.latest_depth.shape
        
        # Divide image into sectors
        n_sectors = 5
        sector_width = w // n_sectors
        
        sector_distances = []
        for i in range(n_sectors):
            x1 = i * sector_width
            x2 = (i + 1) * sector_width
            sector = self.latest_depth[:, x1:x2]
            valid = sector[(sector > 0.1) & (sector < 10.0) & np.isfinite(sector)]
            if len(valid) > 0:
                sector_distances.append(np.median(valid))
            else:
                sector_distances.append(10.0)  # Assume clear if no data
        
        # Find sector with maximum clearance
        best_sector = np.argmax(sector_distances)
        
        # Convert sector to yaw angle (-FOV/2 to +FOV/2)
        fov = 1.22  # ~70 degrees
        angle = (best_sector - n_sectors/2 + 0.5) * (fov / n_sectors)
        
        return angle, sector_distances[best_sector]


def main(args=None):
    rclpy.init(args=args)
    node = CollisionMonitor()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
