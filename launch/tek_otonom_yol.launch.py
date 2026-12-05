import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("rosbot2r")
    gazebo_launch = os.path.join(pkg_share, "launch", "gazebo.launch.py")

    gazebo_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_launch),
        launch_arguments={"world": "kalabalik_dunya.world"}.items(),
    )

    yayalar_cmd = TimerAction(
        period=4.0,
        actions=[
            Node(
                package="rosbot2r",
                executable="koridor_yayalari.py",
                name="koridor_yayalari",
                output="screen",
            )
        ],
    )

    yol_bulucu_cmd = TimerAction(
        period=4.5,
        actions=[
            Node(
                package="rosbot2r",
                executable="dinamik_yol_bulucu.py",
                name="dinamik_yol_bulucu",
                output="screen",
                parameters=[{
                    "goal_x": 10.5,
                    "goal_y": 0.0,
                    "max_speed": 0.78,
                    "max_turn_rate": 2.85,
                    "danger_dist": 4.25,
                    "stop_dist": 1.45,
                    "min_wall_dist": 0.46,
                }],
            )
        ],
    )

    return LaunchDescription([
        gazebo_cmd,
        yayalar_cmd,
        yol_bulucu_cmd,
    ])
