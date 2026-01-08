"""
Unified Drone 3D Navigation System Launch File.

Launches the complete system with one command:
- Orbbec Camera (Gemini 2L)
- ORB-SLAM3 (Visual SLAM for odometry)
- RTAB-Map (3D Mapping and OctoMap)
- Single RViz (Unified visualization)

Usage:
  ros2 launch orbslam3 unified_system.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_orbslam3 = FindPackageShare('orbslam3')
    pkg_orbbec = FindPackageShare('orbbec_camera')
    
    # === LAUNCH ARGUMENTS ===
    orbslam_viz_arg = DeclareLaunchArgument(
        'orbslam_viz', default_value='false',
        description='Enable ORB-SLAM3 GUI visualization'
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Enable RViz visualization'
    )
    
    # === PATHS ===
    camera_launch = PathJoinSubstitution([pkg_orbbec, 'launch', 'gemini2L.launch.py'])
    config_path = PathJoinSubstitution([pkg_orbslam3, 'config', 'rgb-d', 'Orbbec_Gemini2_Performance.yaml'])
    vocab_path = PathJoinSubstitution([pkg_orbslam3, 'vocabulary', 'ORBvoc.txt'])
    rviz_config = PathJoinSubstitution([pkg_orbslam3, 'config', 'slam_mapping.rviz'])
    
    # === CAMERA ===
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(camera_launch),
        launch_arguments={
            'enable_point_cloud': 'true',
            'enable_colored_point_cloud': 'true',
            'depth_registration': 'true',
            'color_width': '640',
            'color_height': '400',
            'color_fps': '30',
            'depth_width': '640',
            'depth_height': '400',
            'depth_fps': '30',
        }.items()
    )
    
    # === ORB-SLAM3 ===
    orbslam3 = Node(
        package='orbslam3',
        executable='rgbd',
        name='orbslam3_rgbd',
        output='screen',
        arguments=[vocab_path, config_path, LaunchConfiguration('orbslam_viz')]
    )
    
    # === RTAB-MAP ===
    rtabmap = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        parameters=[{
            'frame_id': 'camera_color_optical_frame',
            'odom_frame_id': 'odom',
            'map_frame_id': 'map',
            'publish_tf': True,
            'wait_for_transform': 0.5,
            'subscribe_depth': True,
            'subscribe_odom': True,
            'approx_sync': True,
            'queue_size': 30,
            'odom_tf_linear_variance': 0.01,
            'odom_tf_angular_variance': 0.01,
            'Rtabmap/DetectionRate': '1.0',
            'Mem/IncrementalMemory': 'true',
            'Grid/FromDepth': 'true',
            'Grid/RangeMax': '4.0',
            'Grid/CellSize': '0.05',
            'RGBD/CreateOccupancyGrid': 'true',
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
    
    # === POINT CLOUD GENERATOR ===
    point_cloud = Node(
        package='rtabmap_util',
        executable='point_cloud_xyzrgb',
        name='point_cloud_xyzrgb',
        output='screen',
        parameters=[{
            'approx_sync': True,
            'queue_size': 30,
        }],
        remappings=[
            ('rgb/image', '/camera/color/image_raw'),
            ('depth/image', '/camera/depth/image_raw'),
            ('rgb/camera_info', '/camera/color/camera_info'),
            ('cloud', '/camera/point_cloud')
        ]
    )
    
    # === RVIZ ===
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
        rviz_arg,
        camera,
        orbslam3,
        point_cloud,
        rtabmap,
        rviz,
    ])
