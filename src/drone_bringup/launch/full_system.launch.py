"""
Full Autonomous Drone System Launch File.

Launches all components:
- Perception (Camera, ORB-SLAM3, RTAB-Map, YOLO AI)
- Navigation (Unified Planner, Position Controller, Recovery)
- Mission (State Machine, Waypoint Manager, Safety Monitor)
- MAVROS (PX4 Interface)
- RViz (Visualization)

Usage:
  # Development (laptop with USB)
  ros2 launch drone_bringup full_system.launch.py

  # Production (Jetson with UART)
  ros2 launch drone_bringup full_system.launch.py env:=jetson
  
  # Without MAVROS (testing)
  ros2 launch drone_bringup full_system.launch.py mavros:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression, Command
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Package paths
    pkg_bringup = FindPackageShare('drone_bringup')
    pkg_orbslam3 = FindPackageShare('orbslam3')
    pkg_orbbec = FindPackageShare('orbbec_camera')
    
    # === LAUNCH ARGUMENTS ===
    env_arg = DeclareLaunchArgument(
        'env', default_value='laptop',
        description='Environment: laptop (USB) or jetson (UART)')
    
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Launch RViz')
    
    mavros_arg = DeclareLaunchArgument(
        'mavros', default_value='true',
        description='Launch MAVROS for PX4 connection')
    
    ai_perception_arg = DeclareLaunchArgument(
        'ai_perception', default_value='true',
        description='Launch YOLO AI perception')
    
    slam_arg = DeclareLaunchArgument(
        'slam', default_value='true',
        description='Launch ORB-SLAM3 and RTAB-Map')
    
    # === CAMERA ===
    camera_launch = PathJoinSubstitution([pkg_orbbec, 'launch', 'gemini2L.launch.py'])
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
            # Disable camera TF publishing - robot_state_publisher handles TF
            'publish_tf': 'false',
        }.items()
    )
    
    # === ORB-SLAM3 ===
    config_path = PathJoinSubstitution([pkg_orbslam3, 'config', 'rgb-d', 'Orbbec_Gemini2_Performance.yaml'])
    vocab_path = PathJoinSubstitution([pkg_orbslam3, 'vocabulary', 'ORBvoc.txt'])
    
    orbslam3 = Node(
        package='orbslam3',
        executable='rgbd',
        name='orbslam3_rgbd',
        output='screen',
        condition=IfCondition(LaunchConfiguration('slam')),
        arguments=[vocab_path, config_path, 'false']
    )
    
    # === ROBOT STATE PUBLISHER ===
    # Publishes TF tree from URDF: base_link → camera_link → camera_*_optical_frame
    # ORB-SLAM3 publishes: odom → base_link
    # RTAB-Map publishes: map → odom
    urdf_path = PathJoinSubstitution([pkg_bringup, 'urdf', 'drone.urdf'])
    robot_description_content = ParameterValue(Command(['cat ', urdf_path]), value_type=str)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_content,
            'publish_frequency': 30.0,
        }]
    )
    
    # === RTAB-MAP (Mapping) ===
    # Subscribes to odometry from ORB-SLAM3 and publishes map → odom TF
    rtabmap = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        condition=IfCondition(LaunchConfiguration('slam')),
        parameters=[{
            'frame_id': 'base_link',           # Use base_link as robot frame
            'odom_frame_id': 'odom',
            'map_frame_id': 'map',
            'publish_tf': True,                # Publish map → odom only
            'wait_for_transform': 0.5,
            'subscribe_depth': True,
            'subscribe_odom': True,
            'approx_sync': True,
            'queue_size': 30,
            'Rtabmap/DetectionRate': '1.0',
            'Grid/FromDepth': 'true',
            'Grid/3D': 'true',
            'Grid/RayTracing': 'true',
        }],
        remappings=[
            ('rgb/image', '/camera/color/image_raw'),
            ('depth/image', '/camera/depth/image_raw'),
            ('rgb/camera_info', '/camera/color/camera_info'),
            ('odom', '/odom')
        ],
        arguments=['-d']  # Delete previous DB
    )
    

    # Point Cloud Generator
    point_cloud = Node(
        package='rtabmap_util',
        executable='point_cloud_xyzrgb',
        name='point_cloud_xyzrgb',
        output='screen',
        condition=IfCondition(LaunchConfiguration('slam')),
        parameters=[{'approx_sync': True, 'queue_size': 30}],
        remappings=[
            ('rgb/image', '/camera/color/image_raw'),
            ('depth/image', '/camera/depth/image_raw'),
            ('rgb/camera_info', '/camera/color/camera_info'),
            ('cloud', '/camera/point_cloud')
        ]
    )
    
    # === AI PERCEPTION (YOLO + Tracking) ===
    yolo_detector = Node(
        package='drone_perception_ai',
        executable='yolo_detector_node.py',
        name='yolo_detector',
        output='screen',
        condition=IfCondition(LaunchConfiguration('ai_perception')),
        parameters=[{
            'model_path': 'yolov8n.pt',
            'device': 'cuda',
            'confidence_threshold': 0.5,
            'publish_rate': 30.0,
            'visualize': True,
            'image_topic': '/camera/color/image_raw',
        }]
    )
    
    depth_fusion = Node(
        package='drone_perception_ai',
        executable='depth_fusion_node.py',
        name='depth_fusion',
        output='screen',
        condition=IfCondition(LaunchConfiguration('ai_perception')),
        parameters=[{
            'depth_topic': '/camera/depth/image_raw',
            'min_depth': 0.2,
            'max_depth': 10.0,
            'danger_distance': 1.0,
            'warning_distance': 2.0,
        }]
    )
    
    obstacle_tracker = Node(
        package='drone_perception_ai',
        executable='obstacle_tracker_node.py',
        name='obstacle_tracker',
        output='screen',
        condition=IfCondition(LaunchConfiguration('ai_perception')),
        parameters=[{
            'max_track_age': 1.0,
            'association_threshold': 0.5,
            'min_hits': 3,
            'max_miss': 5,
            'danger_distance': 1.0,
            'warning_distance': 2.5,
        }]
    )
    
    # === NAVIGATION (Unified Planner) ===
    unified_planner = Node(
        package='drone_navigation',
        executable='unified_planner_node.py',
        name='unified_planner',
        output='screen',
        parameters=[{
            'max_velocity': 0.5,
            'min_velocity': 0.1,
            'yaw_tolerance': 10.0,
            'yaw_rate': 0.3,
            'waypoint_tolerance': 0.5,
            'danger_distance': 1.0,
            'warning_distance': 2.0,
            'control_rate': 10.0,
        }]
    )
    
    position_controller = Node(
        package='drone_navigation',
        executable='position_controller_node.py',
        name='position_controller',
        output='screen',
        parameters=[{
            'max_velocity': 0.5,
            'max_acceleration': 0.25,
            'position_tolerance': 0.1,
            'yaw_tolerance': 0.1,
            'setpoint_rate': 20.0,
        }]
    )
    
    recovery_behaviors = Node(
        package='drone_navigation',
        executable='recovery_behaviors_node.py',
        name='recovery_behaviors',
        output='screen',
        parameters=[{
            'backup_distance': 0.5,
            'ascend_height': 0.5,
            'max_recovery_attempts': 3,
        }]
    )
    
    # Collision monitor (backup safety)
    collision_monitor = Node(
        package='drone_navigation',
        executable='collision_monitor_node.py',
        name='collision_monitor',
        output='screen',
        parameters=[{
            'min_distance': 0.3,
            'warning_distance': 1.0,
            'check_rate': 20.0,
        }]
    )
    
    # === MISSION LAYER ===
    state_machine = Node(
        package='drone_mission',
        executable='state_machine_node.py',
        name='state_machine',
        output='screen',
        parameters=[{
            'takeoff_altitude': 1.5,
            'home_position_tolerance': 0.5,
        }]
    )
    
    waypoint_manager = Node(
        package='drone_mission',
        executable='waypoint_manager_node.py',
        name='waypoint_manager',
        output='screen',
        parameters=[{
            'default_altitude': 1.5,
            'default_speed': 0.5,
            'waypoint_tolerance': 0.3,
        }]
    )
    
    safety_monitor = Node(
        package='drone_mission',
        executable='safety_monitor_node.py',
        name='safety_monitor',
        output='screen',
        parameters=[{
            'low_battery_threshold': 20.0,
            'critical_battery_threshold': 10.0,
            'geofence_radius': 50.0,
            'geofence_height': 30.0,
        }]
    )
    
    # === MAVROS ===
    mavros_node = Node(
        package='mavros',
        executable='mavros_node',
        name='mavros',
        output='screen',
        condition=IfCondition(LaunchConfiguration('mavros')),
        parameters=[{
            'fcu_url': PythonExpression([
                "'serial:///dev/ttyTHS1:921600' if '",
                LaunchConfiguration('env'),
                "' == 'jetson' else 'serial:///dev/ttyACM0:57600'"
            ]),
            'gcs_url': '',
            'target_system_id': 1,
            'target_component_id': 1,
        }]
    )
    
    # === RVIZ ===
    rviz_config = PathJoinSubstitution([pkg_bringup, 'config', 'drone_visualization.rviz'])
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', rviz_config]
    )
    
    return LaunchDescription([
        # Arguments
        env_arg,
        rviz_arg,
        mavros_arg,
        ai_perception_arg,
        slam_arg,
        
        # Perception
        camera,
        orbslam3,
        robot_state_publisher,  # Publishes TF from URDF
        point_cloud,
        rtabmap,
        
        # AI Perception
        yolo_detector,
        depth_fusion,
        obstacle_tracker,
        
        # Navigation
        unified_planner,
        position_controller,
        recovery_behaviors,
        collision_monitor,
        
        # Mission
        state_machine,
        waypoint_manager,
        safety_monitor,
        
        # MAVROS
        mavros_node,
        
        # Visualization
        rviz,
    ])
