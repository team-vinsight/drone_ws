from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    # RTAB-Map Node
    rtabmap_node = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        parameters=[{
            'frame_id': 'camera_color_optical_frame',
            'subscribe_depth': True,
            'subscribe_odom': True,
            'approx_sync': True,
            'queue_size': 30,
            # Data source configuration
            'rgb/image': '/camera/color/image_raw',
            'depth/image': '/camera/depth/image_raw',
            'camera_info': '/camera/color/camera_info',
            'odom': '/odom', # Connecting to ORB-SLAM3's standard odometry output
        }],
        remappings=[
            ('rgb/image', '/camera/color/image_raw'),
            ('depth/image', '/camera/depth/image_raw'),
            ('rgb/camera_info', '/camera/color/camera_info'),
            ('odom', '/odom')
        ],
        arguments=['-d'] # Delete the database on start (optional, good for testing)
    )

    # Visualization
    rtabmap_viz = Node(
        package='rtabmap_viz',
        executable='rtabmap_viz',
        output='screen',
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

    return LaunchDescription([
        rtabmap_node,
        rtabmap_viz
    ])
