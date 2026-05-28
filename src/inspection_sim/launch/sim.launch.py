import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('inspection_sim')
    world_file = os.path.join(pkg_dir, 'worlds', 'tank_farm.sdf')
    bridge_config = os.path.join(pkg_dir, 'config', 'bridge_params.yaml')
    px4_dir = os.path.expanduser('~/PX4-Autopilot')

    gz_sim = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_file],
        output='screen',
        additional_env={
            'GZ_SIM_RESOURCE_PATH': os.path.join(px4_dir, 'Tools/simulation/gz/models') +
                                    ':' + os.path.join(px4_dir, 'Tools/simulation/gz/worlds'),
        }
    )

    # PX4 SITL: wait 3s for Gazebo to start, then spawn drone
    px4_sitl = TimerAction(
        period=3.0,
        actions=[ExecuteProcess(
            cmd=[
                f'{px4_dir}/build/px4_sitl_default/bin/px4',
                f'{px4_dir}/build/px4_sitl_default/etc',
                '-s', 'etc/init.d-posix/rcS',
            ],
            additional_env={
                'PX4_SYS_AUTOSTART': '4001',
                'PX4_GZ_MODEL': 'x500_depth',
                'PX4_GZ_MODEL_POSE': '0,-10,0.3,0,0,0',
                'PX4_GZ_WORLD': 'tank_farm',
                'GZ_SIM_RESOURCE_PATH': os.path.join(px4_dir, 'Tools/simulation/gz/models'),
            },
            cwd=px4_dir,
            output='screen',
        )]
    )

    # Micro XRCE-DDS agent: bridges PX4 uORB topics to ROS2
    uxrce_agent = TimerAction(
        period=5.0,
        actions=[ExecuteProcess(
            cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'],
            output='screen',
        )]
    )

    # ros_gz_bridge: bridges Gazebo sensor topics to ROS2
    ros_gz_bridge = TimerAction(
        period=4.0,
        actions=[Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['--ros-args', '-p', f'config_file:={bridge_config}'],
            output='screen',
        )]
    )

    return LaunchDescription([gz_sim, px4_sitl, uxrce_agent, ros_gz_bridge])
