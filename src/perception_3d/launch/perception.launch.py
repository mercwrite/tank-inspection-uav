import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('perception_3d'),
        'config', 'rtabmap_params.yaml'
    )

    camera_remappings = [
        ('rgb/image', '/camera/image'),
        ('rgb/camera_info', '/camera/camera_info'),
        ('depth/image', '/camera/depth_image'),
    ]

    # Static TF: base_link → camera_link in optical convention
    # (Z=forward, X=right, Y=down) so RTAB-Map backprojects depth
    # forward instead of upward. Rotation: yaw=-90°, pitch=0, roll=-90°.
    # Position from CameraJoint in x500_depth_rgbd/model.sdf.
    camera_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '--x', '0.12', '--y', '0.03', '--z', '0.242',
            '--yaw', '-1.5707963', '--pitch', '0.0', '--roll', '-1.5707963',
            '--frame-id', 'base_link', '--child-frame-id', 'camera_link',
        ],
        parameters=[{'use_sim_time': True}],
    )

    # Gazebo OdometryPublisher → ros_gz_bridge → /odom.
    # Re-publish the nav_msgs/Odometry pose as a TF odom→base_link so
    # RTAB-Map can look up the drone's pose in the odom frame.
    odom_tf = Node(
        package='perception_3d',
        executable='odom_to_tf',
        output='screen',
        parameters=[{'use_sim_time': True}],
        remappings=[('odom', '/odom')],
    )

    rtabmap = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        namespace='rtabmap',
        output='screen',
        parameters=[config, {'use_sim_time': True}],
        remappings=camera_remappings + [('odom', '/odom')],
    )

    rtabmap_viz = Node(
        package='rtabmap_viz',
        executable='rtabmap_viz',
        name='rtabmap_viz',
        namespace='rtabmap',
        output='screen',
        parameters=[{'use_sim_time': True}],
        remappings=camera_remappings + [('odom', '/odom')],
    )
    
    visual_defect_detector = Node(
            package='perception_3d',
            executable='visual_defect_detector',
            name='visual_defect_detector',
            output='screen',
        )
    
    geometric_defect_detector = Node(
            package='perception_3d',
            executable='geometric_defect_detector',
            name='geometric_defect_detector',
            output='screen',
        )
    
    defect_aggregator = Node(
            package='perception_3d',
            executable='defect_aggregator',
            name='defect_aggregator',
            output='screen',
        )

    return LaunchDescription([camera_tf, odom_tf, rtabmap, rtabmap_viz, visual_defect_detector, geometric_defect_detector, defect_aggregator])
