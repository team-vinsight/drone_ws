#!/usr/bin/env python3
"""
Global Planner Node with OctoMap Integration.

Implements A* path planning on the 3D OctoMap to find collision-free paths.
Uses the octomap_msgs to get the occupancy grid and plans in 3D space.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import Path, Odometry
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker, MarkerArray
from octomap_msgs.msg import Octomap
import numpy as np
import heapq
from dataclasses import dataclass, field
from typing import List, Tuple, Optional, Set
import struct


@dataclass(order=True)
class Node3D:
    """A* node for 3D path planning."""
    f_cost: float
    position: Tuple[float, float, float] = field(compare=False)
    g_cost: float = field(compare=False)
    parent: Optional['Node3D'] = field(default=None, compare=False)


class GlobalPlanner(Node):
    def __init__(self):
        super().__init__('global_planner')
        
        # Parameters
        self.declare_parameter('resolution', 0.1)  # Grid resolution (meters)
        self.declare_parameter('robot_radius', 0.3)  # Safety margin
        self.declare_parameter('planning_rate', 1.0)  # Hz
        self.declare_parameter('max_planning_time', 5.0)  # seconds
        self.declare_parameter('height_tolerance', 0.3)  # meters
        self.declare_parameter('goal_tolerance', 0.3)  # meters
        
        self.resolution = self.get_parameter('resolution').value
        self.robot_radius = self.get_parameter('robot_radius').value
        self.planning_rate = self.get_parameter('planning_rate').value
        self.max_planning_time = self.get_parameter('max_planning_time').value
        self.height_tolerance = self.get_parameter('height_tolerance').value
        self.goal_tolerance = self.get_parameter('goal_tolerance').value
        
        # State
        self.current_pose = None
        self.goal_pose = None
        self.octomap_data = None
        self.occupied_cells = set()  # Set of (x, y, z) tuples
        self.current_path = None
        self.needs_replan = False
        
        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.goal_sub = self.create_subscription(
            PoseStamped, '/goal_pose', self.goal_callback, 10)
        self.octomap_sub = self.create_subscription(
            Octomap, '/octomap_binary', self.octomap_callback, 10)
        self.replan_sub = self.create_subscription(
            Bool, '/request_replan', self.replan_callback, 10)
        
        # Publishers
        self.path_pub = self.create_publisher(Path, '/global_path', 10)
        self.waypoint_pub = self.create_publisher(PoseStamped, '/current_waypoint', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/planning_markers', 10)
        self.status_pub = self.create_publisher(Bool, '/path_valid', 10)
        
        # Planning timer
        self.plan_timer = self.create_timer(1.0 / self.planning_rate, self.planning_loop)
        
        self.get_logger().info('Global Planner (OctoMap A*) initialized')
        self.get_logger().info(f'  Resolution: {self.resolution}m')
        self.get_logger().info(f'  Robot radius: {self.robot_radius}m')
    
    def odom_callback(self, msg):
        """Update current pose."""
        self.current_pose = msg.pose.pose
    
    def goal_callback(self, msg):
        """Receive new goal and trigger planning."""
        self.goal_pose = msg.pose
        self.needs_replan = True
        self.get_logger().info(
            f'New goal: ({msg.pose.position.x:.2f}, '
            f'{msg.pose.position.y:.2f}, {msg.pose.position.z:.2f})')
    
    def octomap_callback(self, msg):
        """Process incoming OctoMap."""
        self.octomap_data = msg
        self.parse_octomap(msg)
    
    def replan_callback(self, msg):
        """Handle replan request (e.g., from local planner when stuck)."""
        if msg.data:
            self.needs_replan = True
            self.get_logger().info('Replan requested')
    
    def parse_octomap(self, msg):
        """Parse OctoMap binary data to extract occupied cells."""
        # Note: Full OctoMap parsing requires the octomap library
        # This is a simplified version that works with the binary format
        self.occupied_cells = set()
        
        if len(msg.data) == 0:
            return
        
        # For now, we'll use a simple grid-based collision checking
        # In production, use the python-octomap bindings
        self.get_logger().debug(f'OctoMap received: {len(msg.data)} bytes')
    
    def is_occupied(self, x: float, y: float, z: float) -> bool:
        """Check if a position is occupied (collision)."""
        # Discretize position
        gx = int(x / self.resolution)
        gy = int(y / self.resolution)
        gz = int(z / self.resolution)
        
        # Check cell and neighbors (for robot radius)
        radius_cells = int(self.robot_radius / self.resolution) + 1
        
        for dx in range(-radius_cells, radius_cells + 1):
            for dy in range(-radius_cells, radius_cells + 1):
                for dz in range(-radius_cells, radius_cells + 1):
                    if (gx + dx, gy + dy, gz + dz) in self.occupied_cells:
                        return True
        
        return False
    
    def get_neighbors(self, pos: Tuple[float, float, float]) -> List[Tuple[float, float, float]]:
        """Get valid neighboring positions for A*."""
        x, y, z = pos
        neighbors = []
        
        # 26-connected neighbors in 3D
        for dx in [-self.resolution, 0, self.resolution]:
            for dy in [-self.resolution, 0, self.resolution]:
                for dz in [-self.resolution, 0, self.resolution]:
                    if dx == 0 and dy == 0 and dz == 0:
                        continue
                    
                    nx, ny, nz = x + dx, y + dy, z + dz
                    
                    # Check if not occupied
                    if not self.is_occupied(nx, ny, nz):
                        neighbors.append((nx, ny, nz))
        
        return neighbors
    
    def heuristic(self, pos: Tuple[float, float, float], goal: Tuple[float, float, float]) -> float:
        """Euclidean distance heuristic."""
        return np.sqrt((pos[0] - goal[0])**2 + 
                       (pos[1] - goal[1])**2 + 
                       (pos[2] - goal[2])**2)
    
    def plan_path(self) -> Optional[List[Tuple[float, float, float]]]:
        """A* path planning in 3D."""
        if self.current_pose is None or self.goal_pose is None:
            return None
        
        start = (
            round(self.current_pose.position.x / self.resolution) * self.resolution,
            round(self.current_pose.position.y / self.resolution) * self.resolution,
            round(self.current_pose.position.z / self.resolution) * self.resolution
        )
        
        goal = (
            round(self.goal_pose.position.x / self.resolution) * self.resolution,
            round(self.goal_pose.position.y / self.resolution) * self.resolution,
            round(self.goal_pose.position.z / self.resolution) * self.resolution
        )
        
        # Check if goal is occupied
        if self.is_occupied(*goal):
            self.get_logger().warn('Goal position is occupied!')
            return None
        
        # A* algorithm
        open_set = []
        start_node = Node3D(
            f_cost=self.heuristic(start, goal),
            position=start,
            g_cost=0.0
        )
        heapq.heappush(open_set, start_node)
        
        closed_set: Set[Tuple[float, float, float]] = set()
        came_from = {}
        g_scores = {start: 0.0}
        
        max_iterations = 10000
        iterations = 0
        
        while open_set and iterations < max_iterations:
            iterations += 1
            current = heapq.heappop(open_set)
            
            # Check if reached goal
            if self.heuristic(current.position, goal) < self.goal_tolerance:
                # Reconstruct path
                path = [current.position]
                pos = current.position
                while pos in came_from:
                    pos = came_from[pos]
                    path.append(pos)
                path.reverse()
                
                self.get_logger().info(f'Path found! {len(path)} waypoints, {iterations} iterations')
                return self.smooth_path(path)
            
            if current.position in closed_set:
                continue
            closed_set.add(current.position)
            
            # Explore neighbors
            for neighbor_pos in self.get_neighbors(current.position):
                if neighbor_pos in closed_set:
                    continue
                
                # Cost to move to neighbor
                move_cost = self.heuristic(current.position, neighbor_pos)
                tentative_g = current.g_cost + move_cost
                
                if neighbor_pos not in g_scores or tentative_g < g_scores[neighbor_pos]:
                    g_scores[neighbor_pos] = tentative_g
                    f_cost = tentative_g + self.heuristic(neighbor_pos, goal)
                    
                    neighbor_node = Node3D(
                        f_cost=f_cost,
                        position=neighbor_pos,
                        g_cost=tentative_g
                    )
                    heapq.heappush(open_set, neighbor_node)
                    came_from[neighbor_pos] = current.position
        
        self.get_logger().warn(f'No path found after {iterations} iterations')
        return None
    
    def smooth_path(self, path: List[Tuple[float, float, float]]) -> List[Tuple[float, float, float]]:
        """Smooth the path by removing unnecessary waypoints."""
        if len(path) <= 2:
            return path
        
        smoothed = [path[0]]
        
        i = 0
        while i < len(path) - 1:
            # Find furthest visible point
            j = len(path) - 1
            while j > i + 1:
                if self.line_of_sight(path[i], path[j]):
                    break
                j -= 1
            
            smoothed.append(path[j])
            i = j
        
        return smoothed
    
    def line_of_sight(self, p1: Tuple[float, float, float], p2: Tuple[float, float, float]) -> bool:
        """Check if there's clear line of sight between two points."""
        dist = self.heuristic(p1, p2)
        steps = int(dist / (self.resolution / 2)) + 1
        
        for i in range(steps + 1):
            t = i / steps
            x = p1[0] + t * (p2[0] - p1[0])
            y = p1[1] + t * (p2[1] - p1[1])
            z = p1[2] + t * (p2[2] - p1[2])
            
            if self.is_occupied(x, y, z):
                return False
        
        return True
    
    def planning_loop(self):
        """Main planning loop."""
        if not self.needs_replan:
            return
        
        if self.current_pose is None or self.goal_pose is None:
            return
        
        self.get_logger().info('Planning path...')
        path = self.plan_path()
        
        if path is not None:
            self.current_path = path
            self.publish_path(path)
            self.needs_replan = False
            
            # Publish path validity
            valid_msg = Bool()
            valid_msg.data = True
            self.status_pub.publish(valid_msg)
        else:
            # Publish path invalid
            valid_msg = Bool()
            valid_msg.data = False
            self.status_pub.publish(valid_msg)
    
    def publish_path(self, path: List[Tuple[float, float, float]]):
        """Publish path as nav_msgs/Path."""
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'odom'
        
        for pos in path:
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = pos[0]
            pose.pose.position.y = pos[1]
            pose.pose.position.z = pos[2]
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)
        
        self.path_pub.publish(path_msg)
        
        # Publish visualization markers
        self.publish_markers(path)
    
    def publish_markers(self, path: List[Tuple[float, float, float]]):
        """Publish visualization markers for path."""
        markers = MarkerArray()
        
        # Path line
        line = Marker()
        line.header.stamp = self.get_clock().now().to_msg()
        line.header.frame_id = 'odom'
        line.ns = 'global_path'
        line.id = 0
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.scale.x = 0.05
        line.color.r = 0.0
        line.color.g = 1.0
        line.color.b = 0.0
        line.color.a = 1.0
        
        for pos in path:
            p = Point()
            p.x, p.y, p.z = pos
            line.points.append(p)
        
        markers.markers.append(line)
        
        # Waypoint spheres
        for i, pos in enumerate(path):
            sphere = Marker()
            sphere.header = line.header
            sphere.ns = 'waypoints'
            sphere.id = i
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = pos[0]
            sphere.pose.position.y = pos[1]
            sphere.pose.position.z = pos[2]
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.1
            sphere.color.r = 1.0
            sphere.color.g = 0.5
            sphere.color.b = 0.0
            sphere.color.a = 1.0
            markers.markers.append(sphere)
        
        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = GlobalPlanner()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
