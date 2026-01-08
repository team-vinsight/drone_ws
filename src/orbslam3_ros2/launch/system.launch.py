"""
Unified launch file for drone SLAM and mapping system.

Arguments:
    orbslam_viz:  Enable ORB-SLAM3 GUI visualization (default: false)
    rtabmap_viz:  Enable RTAB-Map visualizer (default: false)
    rviz:         Enable RViz visualization (default: true)
    mapping:      Enable RTAB-Map mapping (default: true)

Examples:
    # Full system with RViz only (recommended for production)
    ros2 launch orbslam3 system.launch.py

    # Full system with all visualizers
    ros2 launch orbslam3 system.launch.py orbslam_viz:=true rtabmap_viz:=true

    # SLAM only, no mapping
    ros2 launch orbslam3 system.launch.py mapping:=false

    # Headless mode (no visualization)
    ros2 launch orbslam3 system.launch.py rviz:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    pkg_orbslam3 = FindPackageShare('orbslam3')
    pkg_orbbec = FindPackageShare('orbbec_camera')

    # Declare arguments
    orbslam_viz_arg = DeclareLaunchArgument(
        'orbslam_viz', default_value='false',
        description='Enable ORB-SLAM3 GUI visualization'
    )
    rtabmap_viz_arg = DeclareLaunchArgument(
        'rtabmap_viz', default_value='false',
        description='Enable RTAB-Map visualizer'
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Enable RViz visualization'
    )
    mapping_arg = DeclareLaunchArgument(
        'mapping', default_value='true',
        description='Enable RTAB-Map mapping'
    )

    # Paths
    camera_launch = PathJoinSubstitution([pkg_orbbec, 'launch', 'gemini2L.launch.py'])
    config_path = PathJoinSubstitution([pkg_orbslam3, 'config', 'rgb-d', 'Orbbec_Gemini2_Performance.yaml'])
    vocab_path = PathJoinSubstitution([pkg_orbslam3, 'vocabulary', 'ORBvoc.txt'])
    rviz_config = PathJoinSubstitution([pkg_orbslam3, 'config', 'slam_mapping.rviz'])

    # Camera launch
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(camera_launch),
        launch_arguments={
            'enable_point_cloud': 'false',
            'enable_colored_point_cloud': 'false',
            'align_mode': 'HW',
            'depth_width': '640',
            'depth_height': '400',
            'color_width': '640',
            'color_height': '400',
            'depth_fps': '30',
            'color_fps': '30',
        }.items()
    )

    # ORB-SLAM3 RGB-D node
    orbslam3 = Node(
        package='orbslam3',
        executable='rgbd',
        name='orbslam3_rgbd',
        output='screen',
        arguments=[vocab_path, config_path, LaunchConfiguration('orbslam_viz')]
    )

    # RTAB-Map node (conditional)
    rtabmap = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        condition=IfCondition(LaunchConfiguration('mapping')),
        parameters=[{
            'frame_id': 'camera_color_optical_frame',
            'odom_frame_id': 'odom',
            'map_frame_id': 'map',
            'publish_tf': True,                   # Publish map->odom transform
            'wait_for_transform': 0.5,            # Wait longer for TF (was 0.2)
            'subscribe_depth': True,
            'subscribe_odom': True,
            'approx_sync': True,
            'queue_size': 30,
            'odom_tf_linear_variance': 0.01,      # Odometry variance for graph optimization
            'odom_tf_angular_variance': 0.01,
            # Detection and memory
            'Rtabmap/DetectionRate': '1.0',
            'Mem/IncrementalMemory': 'true',
            # Enable cloud map output
            'Grid/FromDepth': 'true',
            'Grid/RangeMax': '4.0',
            'Grid/CellSize': '0.05',
            # Publish cloud map continuously
            'RGBD/CreateOccupancyGrid': 'true',
            # OctoMap configuration for MoveIt2 integration
            'Grid/3D': 'true',
            'Grid/RayTracing': 'true',
        }],
        remappings=[
            ('rgb/image', '/camera/color/image_raw'),
            ('depth/image', '/camera/depth/image_raw'),
            ('rgb/camera_info', '/camera/color/camera_info'),
            ('odom', '/odom')
        ],
        arguments=['-d']
    )

    # Point cloud generator for RViz (converts depth to point cloud)
    point_cloud = Node(
        package='rtabmap_util',
        executable='point_cloud_xyzrgb',
        name='point_cloud_xyzrgb',
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        parameters=[{
            'decimation': 4,
            'voxel_size': 0.02,
            'approx_sync': True,
        }],
        remappings=[
            ('rgb/image', '/camera/color/image_raw'),
            ('depth/image', '/camera/depth/image_raw'),
            ('rgb/camera_info', '/camera/color/camera_info'),
            ('cloud', '/camera/point_cloud')
        ]
    )

    # RTAB-Map visualizer (conditional)
    rtabmap_visualizer = Node(
        package='rtabmap_viz',
        executable='rtabmap_viz',
        name='rtabmap_viz',
        output='screen',
        condition=IfCondition(LaunchConfiguration('rtabmap_viz')),
        parameters=[{
            'frame_id': 'camera_color_optical_frame',
            'subscribe_depth': True,
            'subscribe_odom': True,
            'approx_sync': True,
            'queue_size': 30,
        }],
        remappings=[
            ('rgb/image', '/camera/color/image_raw'),
            ('depth/image', '/camera/depth/image_raw'),
            ('rgb/camera_info', '/camera/color/camera_info'),
            ('odom', '/odom')
        ]
    )

    # RViz (conditional)
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', rviz_config]
    )

    return LaunchDescription([
        orbslam_viz_arg,
        rtabmap_viz_arg,
        rviz_arg,
        mapping_arg,
        camera,
        orbslam3,
        point_cloud,
        rtabmap,
        rtabmap_visualizer,
        rviz,
    ])
