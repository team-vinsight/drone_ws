from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_orbbec_camera = FindPackageShare('orbbec_camera')
    pkg_orbslam3 = FindPackageShare('orbslam3')

    # Path to the camera launch file
    camera_launch_path = PathJoinSubstitution(
        [pkg_orbbec_camera, 'launch', 'gemini2L.launch.py']
    )

    # Using the RGB-D-Inertial configuration
    config_path = PathJoinSubstitution(
        [pkg_orbslam3, 'config', 'rgb-d', 'Orbbec_Gemini2_Performance.yaml']
    )
    
    # Vocabulary path
    vocab_path = PathJoinSubstitution(
        [pkg_orbslam3, 'vocabulary', 'ORBvoc.txt']
    )

    # Visualization argument
    visualization_arg = DeclareLaunchArgument(
        'visualization', default_value='false',
        description='Enable ORB-SLAM3 GUI visualization'
    )

    return LaunchDescription([
        visualization_arg,
        # Launch the camera
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(camera_launch_path),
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
                'enable_accel': 'false',
                'enable_gyro': 'false',
            }.items()
        ),

        # Launch ORB-SLAM3 in RGB-D mode
        Node(
            package='orbslam3',
            executable='rgbd',
            name='orbslam3_rgbd',
            output='screen',
            arguments=[vocab_path, config_path, LaunchConfiguration('visualization')],
            remappings=[
                ('/camera/color/image_raw', '/camera/color/image_raw'),
                ('/camera/depth/image_raw', '/camera/depth/image_raw'),
            ]
        )
    ])
