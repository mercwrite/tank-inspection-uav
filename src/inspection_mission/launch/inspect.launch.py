import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('inspection_mission'),
        'config', 'mission_params.yaml'
    )
    mission_execution = Node(
        package='inspection_mission', 
        executable='mission_executor', 
        name='mission_executor',
        parameters=[config],
        output='screen',
        )
    return LaunchDescription([mission_execution])