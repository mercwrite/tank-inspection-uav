import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node

def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('inspection_mission'),
        'config', 'mission_params.yaml'
    )
    tank_arg = DeclareLaunchArgument('tank', default_value='tank_2',
                                     description='Target tank name')
    mission_execution = Node(
        package='inspection_mission', 
        executable='mission_executor', 
        name='mission_executor',
        parameters=[config],
        output='screen',
        )
    return LaunchDescription([tank_arg, mission_execution])