#!/usr/bin/env python3
"""
YOLOv8 Object Detector Node.

Performs real-time object detection using YOLOv8 for obstacle awareness.
Supports both ONNX (portable) and TensorRT (optimized) models.

Publishes detected objects with bounding boxes, classes, and confidence.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Header, Float32MultiArray
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
from cv_bridge import CvBridge
import cv2
import numpy as np
import time
from dataclasses import dataclass
from typing import List, Tuple, Optional

# Try to import ultralytics, provide helpful message if not installed
try:
    from ultralytics import YOLO
    YOLO_AVAILABLE = True
except ImportError:
    YOLO_AVAILABLE = False


@dataclass
class Detection:
    """Single detection result."""
    class_id: int
    class_name: str
    confidence: float
    bbox: Tuple[int, int, int, int]  # x1, y1, x2, y2
    center: Tuple[int, int]  # center x, y in image
    depth: float = 0.0  # Will be filled by depth fusion


class YoloDetector(Node):
    def __init__(self):
        super().__init__('yolo_detector')
        
        # Parameters
        self.declare_parameter('model_path', 'yolov8n.pt')  # Will auto-download
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('device', 'cuda')  # 'cuda' or 'cpu'
        self.declare_parameter('image_topic', '/camera/color/image_raw')
        self.declare_parameter('publish_rate', 30.0)  # Hz
        self.declare_parameter('visualize', True)
        
        # Indoor obstacle classes of interest (COCO dataset)
        self.declare_parameter('target_classes', [
            0,   # person
            56,  # chair
            57,  # couch
            58,  # potted plant
            59,  # bed
            60,  # dining table
            62,  # TV
            63,  # laptop
            67,  # cell phone
        ])
        
        self.model_path = self.get_parameter('model_path').value
        self.conf_threshold = self.get_parameter('confidence_threshold').value
        self.device = self.get_parameter('device').value
        self.image_topic = self.get_parameter('image_topic').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.visualize = self.get_parameter('visualize').value
        self.target_classes = self.get_parameter('target_classes').value
        
        self.bridge = CvBridge()
        self.model = None
        self.latest_image = None
        self.latest_detections: List[Detection] = []
        self.frame_count = 0
        self.fps = 0.0
        self.last_fps_time = time.time()
        
        # COCO class names (subset for indoor)
        self.class_names = {
            0: 'person', 56: 'chair', 57: 'couch', 58: 'plant',
            59: 'bed', 60: 'table', 62: 'TV', 63: 'laptop', 67: 'phone'
        }
        
        # Initialize YOLO model
        if YOLO_AVAILABLE:
            self.initialize_model()
        else:
            self.get_logger().error(
                'Ultralytics not installed! Run: pip3 install ultralytics')
            self.get_logger().warn('Running in MOCK mode - no real detections')
        
        # Subscribers
        self.image_sub = self.create_subscription(
            Image, self.image_topic, self.image_callback, 10)
        
        # Publishers
        self.detection_image_pub = self.create_publisher(
            Image, '/detections/image', 10)
        self.marker_pub = self.create_publisher(
            MarkerArray, '/detections/markers', 10)
        self.raw_detection_pub = self.create_publisher(
            Float32MultiArray, '/detections/raw', 10)
        
        # Detection timer
        period = 1.0 / self.publish_rate
        self.detect_timer = self.create_timer(period, self.detection_loop)
        
        self.get_logger().info('YOLO Detector initialized')
        self.get_logger().info(f'  Model: {self.model_path}')
        self.get_logger().info(f'  Device: {self.device}')
        self.get_logger().info(f'  Confidence: {self.conf_threshold}')
    
    def initialize_model(self):
        """Load YOLOv8 model."""
        try:
            self.get_logger().info(f'Loading YOLO model: {self.model_path}')
            self.model = YOLO(self.model_path)
            
            # Warm up model
            dummy = np.zeros((480, 640, 3), dtype=np.uint8)
            self.model.predict(dummy, verbose=False)
            
            self.get_logger().info('YOLO model loaded successfully')
        except Exception as e:
            self.get_logger().error(f'Failed to load YOLO model: {e}')
            self.model = None
    
    def image_callback(self, msg):
        """Store latest image."""
        try:
            self.latest_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().error(f'Image conversion error: {e}')
    
    def detection_loop(self):
        """Main detection loop."""
        if self.latest_image is None:
            return
        
        start_time = time.time()
        
        # Run detection
        if self.model is not None:
            detections = self.run_detection(self.latest_image)
        else:
            # Mock mode - no real detections
            detections = []
        
        self.latest_detections = detections
        
        # Calculate FPS
        self.frame_count += 1
        if time.time() - self.last_fps_time > 1.0:
            self.fps = self.frame_count / (time.time() - self.last_fps_time)
            self.frame_count = 0
            self.last_fps_time = time.time()
            self.get_logger().info(f'Detection FPS: {self.fps:.1f}', 
                                    throttle_duration_sec=5.0)
        
        # Publish visualization
        if self.visualize:
            self.publish_detection_image(detections)
        
        # Publish markers
        self.publish_markers(detections)
        
        # Publish raw detections for depth_fusion
        self.publish_raw_detections(detections)
    
    def run_detection(self, image: np.ndarray) -> List[Detection]:
        """Run YOLO detection on image."""
        detections = []
        
        try:
            # Run inference
            results = self.model.predict(
                image,
                conf=self.conf_threshold,
                verbose=False,
                device=self.device
            )
            
            if len(results) == 0:
                return detections
            
            result = results[0]
            
            if result.boxes is None:
                return detections
            
            # Process each detection
            for box in result.boxes:
                class_id = int(box.cls[0])
                
                # Filter to target classes
                if class_id not in self.target_classes:
                    continue
                
                confidence = float(box.conf[0])
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                center_x = (x1 + x2) // 2
                center_y = (y1 + y2) // 2
                
                class_name = self.class_names.get(class_id, f'class_{class_id}')
                
                detection = Detection(
                    class_id=class_id,
                    class_name=class_name,
                    confidence=confidence,
                    bbox=(x1, y1, x2, y2),
                    center=(center_x, center_y)
                )
                detections.append(detection)
        
        except Exception as e:
            self.get_logger().error(f'Detection error: {e}')
        
        return detections
    
    def publish_detection_image(self, detections: List[Detection]):
        """Publish image with detection boxes drawn."""
        if self.latest_image is None:
            return
        
        vis_image = self.latest_image.copy()
        
        for det in detections:
            x1, y1, x2, y2 = det.bbox
            
            # Color based on class (person = red, others = green)
            if det.class_id == 0:  # person
                color = (0, 0, 255)  # Red - high priority
            else:
                color = (0, 255, 0)  # Green - furniture
            
            # Draw bounding box
            cv2.rectangle(vis_image, (x1, y1), (x2, y2), color, 2)
            
            # Draw label
            label = f'{det.class_name}: {det.confidence:.2f}'
            if det.depth > 0:
                label += f' ({det.depth:.1f}m)'
            
            cv2.putText(vis_image, label, (x1, y1 - 10),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
            
            # Draw center point
            cv2.circle(vis_image, det.center, 5, color, -1)
        
        # Draw FPS
        cv2.putText(vis_image, f'FPS: {self.fps:.1f}', (10, 30),
                   cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 255), 2)
        cv2.putText(vis_image, f'Objects: {len(detections)}', (10, 60),
                   cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 255), 2)
        
        # Publish
        try:
            msg = self.bridge.cv2_to_imgmsg(vis_image, 'bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            self.detection_image_pub.publish(msg)
        except Exception as e:
            self.get_logger().error(f'Failed to publish image: {e}')
    
    def publish_raw_detections(self, detections: List[Detection]):
        """Publish raw detection data for depth_fusion node."""
        msg = Float32MultiArray()
        
        # Format: [n_detections, class1, conf1, x1, y1, x2, y2, class2, ...]
        data = [float(len(detections))]
        
        for det in detections:
            data.append(float(det.class_id))
            data.append(det.confidence)
            data.extend([float(x) for x in det.bbox])  # x1, y1, x2, y2
        
        msg.data = data
        self.raw_detection_pub.publish(msg)
    
    
    def publish_markers(self, detections: List[Detection]):
        """Publish RViz markers for detections."""
        marker_array = MarkerArray()
        
        # Delete old markers
        delete_marker = Marker()
        delete_marker.action = Marker.DELETEALL
        marker_array.markers.append(delete_marker)
        
        for i, det in enumerate(detections):
            marker = Marker()
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.header.frame_id = 'camera_color_optical_frame'
            marker.ns = 'detections'
            marker.id = i
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            
            # Position in camera frame (approximate)
            # X is horizontal, Y is vertical, Z is depth
            img_h, img_w = self.latest_image.shape[:2] if self.latest_image is not None else (480, 640)
            
            # Convert image coords to approximate 3D (will be refined by depth fusion)
            marker.pose.position.x = (det.center[0] - img_w/2) / img_w * 2  # -1 to 1
            marker.pose.position.y = (det.center[1] - img_h/2) / img_h * 2  # -1 to 1
            marker.pose.position.z = 2.0  # Default distance, will be updated
            marker.pose.orientation.w = 1.0
            
            # Size based on bounding box
            x1, y1, x2, y2 = det.bbox
            marker.scale.x = (x2 - x1) / img_w
            marker.scale.y = (y2 - y1) / img_h
            marker.scale.z = 0.1
            
            # Color
            if det.class_id == 0:  # person
                marker.color.r = 1.0
                marker.color.g = 0.0
                marker.color.b = 0.0
            else:
                marker.color.r = 0.0
                marker.color.g = 1.0
                marker.color.b = 0.0
            marker.color.a = 0.7
            
            marker.lifetime.sec = 0
            marker.lifetime.nanosec = 200_000_000  # 200ms
            
            # Text label
            text_marker = Marker()
            text_marker.header = marker.header
            text_marker.ns = 'labels'
            text_marker.id = i
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            text_marker.pose.position.x = marker.pose.position.x
            text_marker.pose.position.y = marker.pose.position.y - 0.2
            text_marker.pose.position.z = marker.pose.position.z
            text_marker.scale.z = 0.1
            text_marker.color.r = 1.0
            text_marker.color.g = 1.0
            text_marker.color.b = 1.0
            text_marker.color.a = 1.0
            text_marker.text = f'{det.class_name} {det.confidence:.0%}'
            text_marker.lifetime = marker.lifetime
            
            marker_array.markers.append(marker)
            marker_array.markers.append(text_marker)
        
        self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = YoloDetector()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
