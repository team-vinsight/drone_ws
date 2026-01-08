#!/usr/bin/env python3
"""
Depth Fusion Node.

Combines YOLO detections with depth image to get 3D positions.
Calculates actual distance to each detected object.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import Point, PointStamped
from std_msgs.msg import Float32MultiArray
from visualization_msgs.msg import Marker, MarkerArray
from cv_bridge import CvBridge
import numpy as np
from dataclasses import dataclass
from typing import List, Tuple


@dataclass
class Detection3D:
    """Detection with 3D position."""
    class_id: int
    class_name: str
    confidence: float
    bbox: Tuple[int, int, int, int]
    center_2d: Tuple[int, int]
    position_3d: Tuple[float, float, float]  # x, y, z in camera frame
    distance: float


class DepthFusion(Node):
    def __init__(self):
        super().__init__('depth_fusion')
        
        # Parameters
        self.declare_parameter('rgb_topic', '/camera/color/image_raw')
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('min_depth', 0.2)  # meters
        self.declare_parameter('max_depth', 10.0)  # meters
        self.declare_parameter('danger_distance', 1.0)  # meters
        self.declare_parameter('warning_distance', 2.0)  # meters
        
        # Camera intrinsics (Gemini 2L approximate)
        self.declare_parameter('fx', 380.0)  # focal length x
        self.declare_parameter('fy', 380.0)  # focal length y (fallback)
        self.declare_parameter('cx', 320.0)  # principal point x (fallback)
        self.declare_parameter('cy', 200.0)  # principal point y (fallback)
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        
        self.min_depth = self.get_parameter('min_depth').value
        self.max_depth = self.get_parameter('max_depth').value
        self.danger_dist = self.get_parameter('danger_distance').value
        self.warning_dist = self.get_parameter('warning_distance').value
        
        self.fx = self.get_parameter('fx').value
        self.fy = self.get_parameter('fy').value
        self.cx = self.get_parameter('cx').value
        self.cy = self.get_parameter('cy').value
        
        self.bridge = CvBridge()
        self.depth_image = None
        self.detections_3d: List[Detection3D] = []
        self.camera_info_received = False  # Track if we have real intrinsics
        
        # YOLO detection data (received from detector)
        # Format: [class_id, conf, x1, y1, x2, y2, ...]
        self.latest_detections = []
        
        # Class names
        self.class_names = {
            0: 'person', 56: 'chair', 57: 'couch', 58: 'plant',
            59: 'bed', 60: 'table', 62: 'TV', 63: 'laptop', 67: 'phone'
        }
        
        # Subscribers
        self.depth_sub = self.create_subscription(
            Image, self.get_parameter('depth_topic').value,
            self.depth_callback, 10)
        
        # Detection data subscriber (raw array format)
        self.detection_sub = self.create_subscription(
            Float32MultiArray, '/detections/raw',
            self.detection_callback, 10)
        
        # Camera info subscriber for dynamic intrinsics
        camera_info_topic = self.get_parameter('camera_info_topic').value
        self.camera_info_sub = self.create_subscription(
            CameraInfo, camera_info_topic,
            self.camera_info_callback, 10)
        
        # Publishers
        self.marker_pub = self.create_publisher(
            MarkerArray, '/obstacles/markers_3d', 10)
        self.closest_pub = self.create_publisher(
            PointStamped, '/obstacles/closest', 10)
        
        # Processing timer
        self.process_timer = self.create_timer(0.05, self.process_loop)
        
        self.get_logger().info('Depth Fusion initialized')
        self.get_logger().info(f'  Danger distance: {self.danger_dist}m')
        self.get_logger().info(f'  Warning distance: {self.warning_dist}m')
        self.get_logger().info(f'  Camera info: {camera_info_topic} (waiting for dynamic intrinsics)')
    
    def depth_callback(self, msg):
        """Store depth image."""
        try:
            if msg.encoding == '16UC1':
                self.depth_image = self.bridge.imgmsg_to_cv2(msg, '16UC1')
                self.depth_image = self.depth_image.astype(np.float32) / 1000.0
            elif msg.encoding == '32FC1':
                self.depth_image = self.bridge.imgmsg_to_cv2(msg, '32FC1')
        except Exception as e:
            self.get_logger().error(f'Depth conversion error: {e}')
    
    def detection_callback(self, msg):
        """Receive raw detection data."""
        # Format: [n_detections, class1, conf1, x1, y1, x2, y2, class2, ...]
        self.latest_detections = list(msg.data)
    
    def camera_info_callback(self, msg):
        """Update camera intrinsics from CameraInfo message."""
        # K matrix: [fx, 0, cx, 0, fy, cy, 0, 0, 1]
        K = msg.k
        new_fx = K[0]
        new_fy = K[4]
        new_cx = K[2]
        new_cy = K[5]
        
        # Only update if values are reasonable
        if new_fx > 0 and new_fy > 0:
            if not self.camera_info_received or \
               abs(self.fx - new_fx) > 1.0 or abs(self.fy - new_fy) > 1.0:
                self.fx = new_fx
                self.fy = new_fy
                self.cx = new_cx
                self.cy = new_cy
                self.camera_info_received = True
                self.get_logger().info(
                    f'Camera intrinsics updated: fx={self.fx:.1f}, fy={self.fy:.1f}, '
                    f'cx={self.cx:.1f}, cy={self.cy:.1f}')
    
    def get_depth_at_point(self, x: int, y: int, patch_size: int = 5) -> float:
        """Get depth at image point with median filtering."""
        if self.depth_image is None:
            return 0.0
        
        h, w = self.depth_image.shape
        half = patch_size // 2
        
        # Clamp coordinates
        x1 = max(0, x - half)
        x2 = min(w, x + half + 1)
        y1 = max(0, y - half)
        y2 = min(h, y + half + 1)
        
        patch = self.depth_image[y1:y2, x1:x2]
        valid = patch[(patch > self.min_depth) & (patch < self.max_depth)]
        
        if len(valid) == 0:
            return 0.0
        
        return float(np.median(valid))
    
    def pixel_to_3d(self, u: int, v: int, depth: float) -> Tuple[float, float, float]:
        """Convert pixel coordinates + depth to 3D point."""
        # Camera optical frame: Z forward, X right, Y down
        z = depth
        x = (u - self.cx) * depth / self.fx
        y = (v - self.cy) * depth / self.fy
        
        return (x, y, z)
    
    def process_loop(self):
        """Process detections and add depth."""
        if self.depth_image is None:
            return
        
        self.detections_3d = []
        closest_distance = float('inf')
        closest_point = None
        
        # Parse detection data
        if len(self.latest_detections) > 0:
            n_det = int(self.latest_detections[0])
            idx = 1
            
            for _ in range(n_det):
                if idx + 6 > len(self.latest_detections):
                    break
                
                class_id = int(self.latest_detections[idx])
                conf = self.latest_detections[idx + 1]
                x1 = int(self.latest_detections[idx + 2])
                y1 = int(self.latest_detections[idx + 3])
                x2 = int(self.latest_detections[idx + 4])
                y2 = int(self.latest_detections[idx + 5])
                idx += 6
                
                # Get center point
                cx = (x1 + x2) // 2
                cy = (y1 + y2) // 2
                
                # Get depth at center
                depth = self.get_depth_at_point(cx, cy)
                
                if depth > 0:
                    # Convert to 3D
                    x, y, z = self.pixel_to_3d(cx, cy, depth)
                    
                    det = Detection3D(
                        class_id=class_id,
                        class_name=self.class_names.get(class_id, f'class_{class_id}'),
                        confidence=conf,
                        bbox=(x1, y1, x2, y2),
                        center_2d=(cx, cy),
                        position_3d=(x, y, z),
                        distance=depth
                    )
                    self.detections_3d.append(det)
                    
                    if depth < closest_distance:
                        closest_distance = depth
                        closest_point = (x, y, z)
        
        # Also check depth image center for objects not detected by YOLO
        h, w = self.depth_image.shape
        center_depth = self.get_depth_at_point(w // 2, h // 2, patch_size=20)
        
        if 0 < center_depth < closest_distance:
            closest_distance = center_depth
            x, y, z = self.pixel_to_3d(w // 2, h // 2, center_depth)
            closest_point = (x, y, z)
        
        # Publish markers
        self.publish_markers()
        
        # Publish closest obstacle
        if closest_point is not None:
            msg = PointStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'camera_color_optical_frame'
            msg.point.x, msg.point.y, msg.point.z = closest_point
            self.closest_pub.publish(msg)
    
    def publish_markers(self):
        """Publish 3D markers for detected objects."""
        marker_array = MarkerArray()
        
        # Delete old
        delete = Marker()
        delete.action = Marker.DELETEALL
        marker_array.markers.append(delete)
        
        for i, det in enumerate(self.detections_3d):
            # Sphere at detection position
            marker = Marker()
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.header.frame_id = 'camera_color_optical_frame'
            marker.ns = 'obstacles_3d'
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            
            marker.pose.position.x = det.position_3d[0]
            marker.pose.position.y = det.position_3d[1]
            marker.pose.position.z = det.position_3d[2]
            marker.pose.orientation.w = 1.0
            
            # Size based on distance
            marker.scale.x = marker.scale.y = marker.scale.z = 0.3
            
            # Color based on danger level
            if det.distance < self.danger_dist:
                marker.color.r = 1.0
                marker.color.g = 0.0
            elif det.distance < self.warning_dist:
                marker.color.r = 1.0
                marker.color.g = 0.5
            else:
                marker.color.r = 0.0
                marker.color.g = 1.0
            marker.color.b = 0.0
            marker.color.a = 0.8
            
            marker.lifetime.nanosec = 200_000_000
            marker_array.markers.append(marker)
            
            # Text with distance
            text = Marker()
            text.header = marker.header
            text.ns = 'labels_3d'
            text.id = i
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position = marker.pose.position
            text.pose.position.y -= 0.3
            text.scale.z = 0.15
            text.color.r = text.color.g = text.color.b = 1.0
            text.color.a = 1.0
            text.text = f'{det.class_name} {det.distance:.1f}m'
            text.lifetime = marker.lifetime
            marker_array.markers.append(text)
        
        self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = DepthFusion()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
