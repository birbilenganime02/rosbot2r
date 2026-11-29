import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare("rosbot2r").find("rosbot2r")
    rtabmap_launch_file = os.path.join(
        FindPackageShare("rtabmap_launch").find("rtabmap_launch"),
        "launch",
        "rtabmap.launch.py",
    )
    devriye_script = "/root/rosbot_ws/src/rosbot2r/scripts/otonom_devriye.py"

    world_arg = DeclareLaunchArgument(
        "world",
        default_value="sabit_insanli_koridor.world",
        description="Dunya dosyasi",
    )

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, "launch", "gazebo.launch.py")),
        launch_arguments={"world": LaunchConfiguration("world")}.items(),
    )

    rtabmap_launch = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(rtabmap_launch_file),
                launch_arguments={
                    "use_sim_time": "true",
                    "visual_odometry": "false",
                    "icp_odometry": "false",
                    "odom_topic": "/odom",
                    "frame_id": "base_link",
                    "rtabmap_args": (
                        "--delete_db_on_start "
                        "--Reg/Strategy 1 "
                        "--Reg/Force3DoF true "
                        "--RGBD/NeighborLinkRefining true "
                        "--RGBD/ProximityBySpace true "
                        "--RGBD/OptimizeMaxError 0.4 "
                        "--RGBD/AngularUpdate 0.01 "
                        "--RGBD/LinearUpdate 0.01 "
                        "--Grid/Sensor 1 "
                        "--Grid/FromDepth true "
                        "--Grid/DepthMax 6.5 "
                        "--Grid/DepthMin 0.15 "
                        "--Grid/MaxGroundHeight 0.05 "
                        "--Grid/MinObstacleHeight 0.05 "
                        "--Grid/MaxObstacleHeight 2.5 "
                        "--Grid/RayTracing false "
                        "--Grid/3D false "
                        "--Grid/CellSize 0.02 "
                        "--Grid/ProbHit 0.99 "
                        "--Grid/ProbMiss 0.01 "
                        "--Grid/OccupancyThr 0.15 "
                        "--Grid/NoiseFilteringRadius 0.02 "
                        "--Grid/NoiseFilteringMinNeighbors 1 "
                        "--Grid/RangeMax 16.0"
                    ),
                    "rgb_topic": "/camera/depth_camera/image_raw",
                    "depth_topic": "/camera/depth_camera/depth/image_raw",
                    "camera_info_topic": "/camera/depth_camera/camera_info",
                    "scan_topic": "/scan",
                    "subscribe_scan": "true",
                    "subscribe_rgb": "true",
                    "subscribe_depth": "true",
                    "approx_sync": "true",
                    "approx_sync_max_interval": "0.15",
                    "rviz": "true",
                }.items(),
            )
        ],
    )

    devriye_node = TimerAction(
        period=10.0,
        actions=[
            ExecuteProcess(
                cmd=["python3", devriye_script, "--ros-args", "-p", "use_sim_time:=true"],
                output="screen",
            )
        ],
    )

    return LaunchDescription([
        world_arg,
        gazebo_launch,
        rtabmap_launch,
        devriye_node,
    ])
