import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg_share = get_package_share_directory('robot_description')
    gz_share = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(
        pkg_share, 'urdf', 'robot_gazebo.urdf.xacro'
    )

    world_file = os.path.join(
        pkg_share, 'worlds', 'scorbot_world.sdf'
    )

    gz_launch_file = os.path.join(
        gz_share, 'launch', 'gz_sim.launch.py'
    )

    robot_description = Command([
        'xacro ',
        xacro_file
    ])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch_file),
        launch_arguments={
            'gz_args': f'-r -v 4 {world_file}'
        }.items()
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        output='screen'
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }]
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', '/robot_description',
            '-name', 'scorbot',
            '-x', '0',
            '-y', '0',
            '-z', '0.05'
        ],
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        clock_bridge,
        robot_state_publisher,
        TimerAction(
            period=3.0,
            actions=[spawn_robot]
        )
    ])
