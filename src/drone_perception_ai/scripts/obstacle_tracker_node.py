#!/usr/bin/env python3
"""
Obstacle Tracker Node.

Tracks detected objects over time using simple tracking.
Estimates velocity and predicts future positions.
Calculates threat level based on distance and motion.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, PointStamped, Vector3
from std_msgs.msg import Float32, Bool
from visualization_msgs.msg import Marker, MarkerArray
import numpy as np
from dataclasses import dataclass, field
from typing import List, Dict, Optional
import math
import time


@dataclass
class TrackedObject:
    """Object being tracked over time."""
    id: int
    class_id: int
    class_name: str
    position: np.ndarray  # [x, y, z]
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))
    last_seen: float = 0.0
    confidence: float = 0.5
    hit_count: int = 1
    miss_count: int = 0
    threat_level: float = 0.0
    
    # Kalman filter state
    P: np.ndarray = field(default_factory=lambda: np.eye(6) * 0.1)  # Covariance
    
    def predict(self, dt: float):
        """Predict next position using constant velocity model."""
        self.position = self.position + self.velocity * dt
    
    def update(self, measurement: np.ndarray, confidence: float):
        """Update with new measurement."""
        # Simple exponential smoothing
        alpha = 0.4
        old_pos = self.position.copy()
        self.position = alpha * measurement + (1 - alpha) * self.position
        
        # Estimate velocity
        dt = 0.1  # Approximate time step
        new_vel = (self.position - old_pos) / dt
        self.velocity = alpha * new_vel + (1 - alpha) * self.velocity
        
        self.confidence = confidence
        self.hit_count += 1
        self.miss_count = 0
        # Note: last_seen is now set by the caller using ROS time


class ObstacleTracker(Node):
    def __init__(self):
        super().__init__('obstacle_tracker')
        
        # Parameters
        self.declare_parameter('max_track_age', 1.0)  # seconds before deleting
        self.declare_parameter('association_threshold', 0.5)  # meters
        self.declare_parameter('min_hits', 3)  # frames before confirmed
        self.declare_parameter('max_miss', 5)  # frames before deleted
        self.declare_parameter('danger_distance', 1.0)  # meters
        self.declare_parameter('warning_distance', 2.5)  # meters
        self.declare_parameter('prediction_horizon', 2.0)  # seconds
        
        self.max_age = self.get_parameter('max_track_age').value
        self.assoc_thresh = self.get_parameter('association_threshold').value
        self.min_hits = self.get_parameter('min_hits').value
        self.max_miss = self.get_parameter('max_miss').value
        self.danger_dist = self.get_parameter('danger_distance').value
        self.warning_dist = self.get_parameter('warning_distance').value
        self.pred_horizon = self.get_parameter('prediction_horizon').value
        
        self.tracks: Dict[int, TrackedObject] = {}
        self.next_id = 0
        
        # Subscribers
        self.obstacle_sub = self.create_subscription(
            PointStamped, '/obstacles/closest',
            self.obstacle_callback, 10)
        
        # Publishers
        self.threat_pub = self.create_publisher(Float32, '/threat_level', 10)
        self.danger_pub = self.create_publisher(Bool, '/obstacle_danger', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/tracked_obstacles', 10)
        
        # Update timer
        self.update_timer = self.create_timer(0.1, self.update_loop)
        
        # Store last update time as ROS time (seconds)
        self._last_update_time = None
        
        self.get_logger().info('Obstacle Tracker initialized')
    
    def obstacle_callback(self, msg):
        """Receive closest obstacle position."""
        pos = np.array([msg.point.x, msg.point.y, msg.point.z])
        
        # Find matching track or create new one
        best_match = None
        best_dist = float('inf')
        
        for track_id, track in self.tracks.items():
            dist = np.linalg.norm(track.position - pos)
            if dist < self.assoc_thresh and dist < best_dist:
                best_dist = dist
                best_match = track_id
        
        if best_match is not None:
            self.tracks[best_match].update(pos, 1.0)
            self.tracks[best_match].last_seen = self._get_ros_time_sec()
        else:
            # New track
            new_track = TrackedObject(
                id=self.next_id,
                class_id=0,  # Unknown
                class_name='obstacle',
                position=pos,
                last_seen=self._get_ros_time_sec()
            )
            self.tracks[self.next_id] = new_track
            self.next_id += 1
    
    def _get_ros_time_sec(self) -> float:
        """Get current ROS time in seconds."""
        return self.get_clock().now().nanoseconds / 1e9
    
    def update_loop(self):
        """Main update loop."""
        now = self._get_ros_time_sec()
        
        if self._last_update_time is None:
            self._last_update_time = now
            return
        
        dt = now - self._last_update_time
        self._last_update_time = now
        
        # Predict all tracks
        for track in self.tracks.values():
            track.predict(dt)
            
            # Increment miss count if not seen
            if now - track.last_seen > 0.15:
                track.miss_count += 1
        
        # Remove old tracks
        to_remove = []
        for track_id, track in self.tracks.items():
            if track.miss_count > self.max_miss:
                to_remove.append(track_id)
            elif now - track.last_seen > self.max_age:
                to_remove.append(track_id)
        
        for track_id in to_remove:
            del self.tracks[track_id]
        
        # Calculate threat level
        max_threat = 0.0
        danger = False
        
        for track in self.tracks.values():
            if track.hit_count < self.min_hits:
                continue  # Not confirmed yet
            
            # Distance-based threat
            distance = np.linalg.norm(track.position)
            
            if distance < self.danger_dist:
                dist_threat = 1.0
                danger = True
            elif distance < self.warning_dist:
                dist_threat = 1.0 - (distance - self.danger_dist) / (self.warning_dist - self.danger_dist)
            else:
                dist_threat = 0.0
            
            # Velocity-based threat (approaching)
            closing_speed = -track.velocity[2]  # Z is forward
            vel_threat = max(0, min(1, closing_speed / 1.0))  # Normalize to 1 m/s
            
            # Combined threat
            threat = 0.7 * dist_threat + 0.3 * vel_threat
            track.threat_level = threat
            
            if threat > max_threat:
                max_threat = threat
        
        # Publish threat level
        threat_msg = Float32()
        threat_msg.data = float(max_threat)
        self.threat_pub.publish(threat_msg)
        
        # Publish danger flag
        danger_msg = Bool()
        danger_msg.data = danger
        self.danger_pub.publish(danger_msg)
        
        # Publish markers
        self.publish_markers()
    
    def publish_markers(self):
        """Publish tracked obstacle markers."""
        marker_array = MarkerArray()
        
        # Delete old
        delete = Marker()
        delete.action = Marker.DELETEALL
        marker_array.markers.append(delete)
        
        for track in self.tracks.values():
            if track.hit_count < self.min_hits:
                continue
            
            # Position marker
            marker = Marker()
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.header.frame_id = 'camera_color_optical_frame'
            marker.ns = 'tracked'
            marker.id = track.id
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            
            marker.pose.position.x = float(track.position[0])
            marker.pose.position.y = float(track.position[1])
            marker.pose.position.z = float(track.position[2])
            marker.pose.orientation.w = 1.0
            
            marker.scale.x = marker.scale.y = marker.scale.z = 0.4
            
            # Color based on threat
            if track.threat_level > 0.7:
                marker.color.r = 1.0
                marker.color.g = 0.0
            elif track.threat_level > 0.3:
                marker.color.r = 1.0
                marker.color.g = 0.5
            else:
                marker.color.r = 0.0
                marker.color.g = 1.0
            marker.color.b = 0.0
            marker.color.a = 0.8
            
            marker.lifetime.nanosec = 300_000_000
            marker_array.markers.append(marker)
            
            # Velocity arrow
            if np.linalg.norm(track.velocity) > 0.1:
                arrow = Marker()
                arrow.header = marker.header
                arrow.ns = 'velocity'
                arrow.id = track.id
                arrow.type = Marker.ARROW
                arrow.action = Marker.ADD
                
                start = Point()
                start.x, start.y, start.z = track.position
                
                end = Point()
                end_pos = track.position + track.velocity * self.pred_horizon
                end.x, end.y, end.z = end_pos
                
                arrow.points = [start, end]
                arrow.scale.x = 0.05
                arrow.scale.y = 0.1
                arrow.color.r = 1.0
                arrow.color.g = 1.0
                arrow.color.a = 0.8
                arrow.lifetime = marker.lifetime
                marker_array.markers.append(arrow)
        
        self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleTracker()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
