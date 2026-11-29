import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    TimerAction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node
from launch.substitutions import Command


def generate_launch_description():

    pkg_share = get_package_share_directory('scorbot_simulation')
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

    controllers_file = os.path.join(
        pkg_share,
        'config',
        'controllers.yaml'
    )

    robot_description = Command([
        'xacro ',
        xacro_file,
        ' controllers_file:=',
        controllers_file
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
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }],
        output='screen'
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

    joint_state_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager',
            '/controller_manager',
            '--controller-manager-timeout',
            '120'
        ],
        output='screen'
    )

    trajectory_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_trajectory_controller',
            '--controller-manager',
            '/controller_manager',
            '--controller-manager-timeout',
            '120',
            '--param-file',
            controllers_file
        ],
        output='screen'
    )

    gripper_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'gripper_trajectory_controller',
            '--controller-manager',
            '/controller_manager',
            '--controller-manager-timeout',
            '120',
            '--param-file',
            controllers_file
        ],
        output='screen'
    )

    start_joint_state = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[joint_state_spawner]
        )
    )

    start_trajectory = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_spawner,
            on_exit=[trajectory_spawner]
        )
    )

    start_gripper = RegisterEventHandler(
        OnProcessExit(
            target_action=trajectory_spawner,
            on_exit=[gripper_spawner]
        )
    )

    return LaunchDescription([
        gazebo,
        clock_bridge,
        robot_state_publisher,
        TimerAction(
            period=3.0,
            actions=[spawn_robot]
        ),
        start_joint_state,
        start_trajectory,
        start_gripper
    ])
