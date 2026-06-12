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

    # Our models directory comes first so Gazebo finds x500_depth_rgbd here
    # before PX4's x500_depth. PX4's paths follow for x500_base and OakD-Lite.
    gz_resource_path = ':'.join(filter(None, [
        os.path.join(pkg_dir, 'models'),  # inspection_sim/share/inspection_sim/models
        os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
        os.path.join(px4_dir, 'Tools/simulation/gz/models'),
        os.path.join(px4_dir, 'Tools/simulation/gz/worlds'),
    ]))

    gz_sim = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_file],
        output='screen',
        additional_env={'GZ_SIM_RESOURCE_PATH': gz_resource_path}
    )

    # PX4 SITL: wait 5s for Gazebo to fully load, then attach to pre-spawned model
    px4_sitl = TimerAction(
        period=5.0,
        actions=[ExecuteProcess(
            cmd=[
                f'{px4_dir}/build/px4_sitl_default/bin/px4',
                f'{px4_dir}/build/px4_sitl_default/etc',
                '-s', 'etc/init.d-posix/rcS',
            ],
            additional_env={
                'PX4_SYS_AUTOSTART': '4002',
                # Attach to the model pre-included in tank_farm.sdf instead
                # of spawning dynamically — ensures camera sensors initialise
                # with the world renderer.
                'PX4_GZ_MODEL_NAME': 'x500_depth_0',
                'PX4_GZ_WORLD': 'tank_farm',
                'GZ_SIM_RESOURCE_PATH': gz_resource_path,
            },
            cwd=px4_dir,
            output='screen',
        )]
    )

    # Micro XRCE-DDS agent: wait for PX4 to boot before bridging
    uxrce_agent = TimerAction(
        period=12.0,
        actions=[ExecuteProcess(
            cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'],
            output='screen',
        )]
    )

    # ros_gz_bridge: bridges Gazebo sensor topics to ROS2
    ros_gz_bridge = TimerAction(
        period=6.0,
        actions=[Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['--ros-args', '-p', f'config_file:={bridge_config}'],
            output='screen',
        )]
    )

    # MAVProxy: lightweight GCS that sends heartbeats so PX4's GCS check passes
    mavproxy = TimerAction(
        period=14.0,
        actions=[ExecuteProcess(
            cmd=['mavproxy.py', '--master=udp:127.0.0.1:14550', '--daemon'],
            output='screen',
        )]
    )

    return LaunchDescription([gz_sim, px4_sitl, uxrce_agent, ros_gz_bridge, mavproxy])
