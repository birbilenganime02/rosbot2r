import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("rosbot2r")
    nav2_launch = os.path.join(pkg_share, "launch", "nav2_kalabalik.launch.py")

    goal_x_arg = DeclareLaunchArgument("goal_x", default_value="10.5")
    goal_y_arg = DeclareLaunchArgument("goal_y", default_value="0.0")
    send_goal_arg = DeclareLaunchArgument("send_goal", default_value="true")

    nav2_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch)
    )

    adaptif_yonetici_node = TimerAction(
        period=4.0,
        actions=[
            Node(
                package="rosbot2r",
                executable="nav2_adaptif_yonetici.py",
                name="nav2_adaptif_yonetici",
                output="screen",
                parameters=[{
                    "use_sim_time": True,
                    "goal_x": LaunchConfiguration("goal_x"),
                    "goal_y": LaunchConfiguration("goal_y"),
                    "send_goal": LaunchConfiguration("send_goal"),
                }],
            )
        ],
    )

    return LaunchDescription([
        goal_x_arg,
        goal_y_arg,
        send_goal_arg,
        nav2_cmd,
        adaptif_yonetici_node,
    ])
