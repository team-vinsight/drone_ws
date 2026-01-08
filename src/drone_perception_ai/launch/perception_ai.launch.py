"""
AI Perception Launch File.

Launches YOLO detection, depth fusion, and obstacle tracking nodes.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Arguments
    model_arg = DeclareLaunchArgument(
        'model', default_value='yolov8n.pt',
        description='YOLOv8 model file')
    
    device_arg = DeclareLaunchArgument(
        'device', default_value='cuda',
        description='Inference device: cuda or cpu')
    
    visualize_arg = DeclareLaunchArgument(
        'visualize', default_value='true',
        description='Publish visualization images')
    
    # YOLO Detector
    yolo_detector = Node(
        package='drone_perception_ai',
        executable='yolo_detector_node.py',
        name='yolo_detector',
        output='screen',
        parameters=[{
            'model_path': LaunchConfiguration('model'),
            'device': LaunchConfiguration('device'),
            'confidence_threshold': 0.5,
            'publish_rate': 30.0,
            'visualize': LaunchConfiguration('visualize'),
            'image_topic': '/camera/color/image_raw',
        }]
    )
    
    # Depth Fusion
    depth_fusion = Node(
        package='drone_perception_ai',
        executable='depth_fusion_node.py',
        name='depth_fusion',
        output='screen',
        parameters=[{
            'depth_topic': '/camera/depth/image_raw',
            'min_depth': 0.2,
            'max_depth': 10.0,
            'danger_distance': 1.0,
            'warning_distance': 2.0,
        }]
    )
    
    # Obstacle Tracker
    obstacle_tracker = Node(
        package='drone_perception_ai',
        executable='obstacle_tracker_node.py',
        name='obstacle_tracker',
        output='screen',
        parameters=[{
            'max_track_age': 1.0,
            'association_threshold': 0.5,
            'min_hits': 3,
            'max_miss': 5,
            'danger_distance': 1.0,
            'warning_distance': 2.5,
        }]
    )
    
    return LaunchDescription([
        model_arg,
        device_arg,
        visualize_arg,
        yolo_detector,
        depth_fusion,
        obstacle_tracker,
    ])
