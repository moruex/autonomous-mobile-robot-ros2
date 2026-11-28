
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    gazebo_launch = PathJoinSubstitution([
        FindPackageShare('ros_gz_sim'),
        'launch',
        'gz_sim.launch.py'
    ])

    world_file = PathJoinSubstitution([
        FindPackageShare('robot_bringup'),
        'worlds',
        'empty_world.sdf'
    ])

    urdf_file = PathJoinSubstitution([
        FindPackageShare('robot_description'),
        'urdf',
        'mobile_robot.urdf.xacro'
    ])

    robot_description = {
        'robot_description': Command([
            'xacro ',
            urdf_file
        ])
    }

    return LaunchDescription([

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={
                'gz_args': ['-r ', world_file]
            }.items()
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[robot_description]
        ),

        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package='ros_gz_sim',
                    executable='create',
                    arguments=[
                        '-topic', 'robot_description',
                        '-name', 'mobile_robot',
                        '-z', '0.14'
                    ],
                    output='screen'
                )
            ]
        )

    ])

