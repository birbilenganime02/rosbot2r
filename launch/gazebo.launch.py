import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    pkg_share = FindPackageShare(package='rosbot2r').find('rosbot2r')
    urdf_file = os.path.join(pkg_share, 'urdf', 'rosbot.urdf')

    world_arg = DeclareLaunchArgument(
        'world',
        default_value='bos_dunya.world',
        description='Kullanilacak dunya dosyasi'
    )

    world_path = PathJoinSubstitution([
        '/root/rosbot_ws/src/rosbot2r/worlds',
        LaunchConfiguration('world')
    ])

    with open(urdf_file, 'r', encoding='utf-8') as infp:
        robot_description_content = infp.read()

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_content, 'use_sim_time': True}]
    )

    gazebo_server = ExecuteProcess(
        cmd=['gzserver', '--verbose', world_path, '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so'],
        output='screen'
    )

    gazebo_client = ExecuteProcess(
        cmd=['gzclient'],
        output='screen'
    )

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-file', urdf_file, '-entity', 'rosbot2r', '-x', '-10.5', '-y', '0.0', '-z', '0.2', '-Y', '0.0'],
        output='screen'
    )

    return LaunchDescription([
        world_arg,
        gazebo_server,
        gazebo_client,
        robot_state_publisher_node,
        spawn_entity
    ])
