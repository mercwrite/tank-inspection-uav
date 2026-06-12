from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('inspection_sim'),
                         'launch', 'sim.launch.py')
        )
    )
    # Wait for sim + PX4 to boot before starting mission and perception
    mission = TimerAction(
        period=10.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('inspection_mission'),
                             'launch', 'inspect.launch.py')
            )
        )]
    )
    perception = TimerAction(
        period=10.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('perception_3d'),
                             'launch', 'perception.launch.py')
            )
        )]
    )
    viz = TimerAction(
        period=12.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('inspection_viz'),
                             'launch', 'viz.launch.py')
            )
        )]
    )
    return LaunchDescription([sim, mission, perception, viz])