import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("rosbot2r")
    default_world = os.path.join(pkg_share, "worlds", "kalabalik_dunya.world")
    default_rviz = os.path.join(pkg_share, "rviz", "hareketli_otonom.rviz")

    world_arg = DeclareLaunchArgument("world", default_value=default_world)
    rviz_arg = DeclareLaunchArgument("rviz_config", default_value=default_rviz)

    gazebo_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, "launch", "gazebo.launch.py")),
        launch_arguments={"world": LaunchConfiguration("world")}.items(),
    )

    yayalar_cmd = TimerAction(
        period=4.0,
        actions=[
            Node(
                package="rosbot2r",
                executable="koridor_yayalari.py",
                name="koridor_yayalari",
                output="screen",
            ),
            Node(
                package="rosbot2r",
                executable="yaya_yogunluk.py",
                name="yaya_yogunluk",
                parameters=[{"use_sim_time": True}],
                output="screen",
            ),
        ],
    )

    yol_bulucu_cmd = TimerAction(
        period=5.0,
        actions=[
            Node(
                package="rosbot2r",
                executable="dinamik_yol_bulucu.py",
                name="dinamik_yol_bulucu",
                output="screen",
            )
        ],
    )

    rviz_cmd = TimerAction(
        period=6.0,
        actions=[
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", LaunchConfiguration("rviz_config")],
                parameters=[{"use_sim_time": True}],
                output="screen",
            )
        ],
    )

    return LaunchDescription([
        world_arg,
        rviz_arg,
        gazebo_cmd,
        yayalar_cmd,
        yol_bulucu_cmd,
        rviz_cmd,
    ])
