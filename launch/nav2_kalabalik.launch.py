import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav2_bringup_dir = FindPackageShare("nav2_bringup").find("nav2_bringup")

    map_arg = DeclareLaunchArgument(
        "map",
        default_value="/root/rosbot_ws/src/rosbot2r/maps/kalabalik_harita.yaml",
        description="Harita YAML dosyasi",
    )

    params_arg = DeclareLaunchArgument(
        "params_file",
        default_value="/root/rosbot_ws/src/rosbot2r/config/nav2_kalabalik.yaml",
        description="Nav2 parametre dosyasi",
    )

    rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Nav2 RViz arayuzunu ac",
    )

    bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup_dir, "launch", "bringup_launch.py")),
        launch_arguments={
            "use_sim_time": "true",
            "autostart": "true",
            "map": LaunchConfiguration("map"),
            "params_file": LaunchConfiguration("params_file"),
        }.items(),
    )

    rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup_dir, "launch", "rviz_launch.py")),
        launch_arguments={
            "use_sim_time": "true",
        }.items(),
    )

    return LaunchDescription([
        map_arg,
        params_arg,
        rviz_arg,
        bringup_launch,
        rviz_launch,
    ])
