import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("rosbot2r")
    nav2_launch = os.path.join(pkg_share, "launch", "nav2_kalabalik.launch.py")
    script_path = os.path.join(pkg_share, "lib", "rosbot2r", "akilli_yol_bulucu.py")

    nav2_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch)
    )

    akilli_yol_node = TimerAction(
        period=4.0,
        actions=[
            Node(
                package="rosbot2r",
                executable="akilli_yol_bulucu.py",
                name="akilli_yol_bulucu",
                output="screen",
                parameters=[{
                    "goal_x": 10.5,
                    "goal_y": 0.0,
                    "max_speed": 0.20,
                    "avoid_dist": 0.95,
                    "stop_dist": 0.42,
                }],
            ) if os.path.exists(script_path) else Node(
                package="rosbot2r",
                executable="akilli_yol_bulucu.py",
                name="akilli_yol_bulucu",
                output="screen",
            )
        ],
    )

    return LaunchDescription([
        nav2_cmd,
        akilli_yol_node,
    ])
