from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    world_arg = DeclareLaunchArgument(
        'world',
        default_value='empty_world.sdf',
        description='World file name in robot_bringup/worlds'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    gazebo_launch = PathJoinSubstitution([
        FindPackageShare('ros_gz_sim'),
        'launch',
        'gz_sim.launch.py'
    ])

    world_file = PathJoinSubstitution([
        FindPackageShare('robot_bringup'),
        'worlds',
        LaunchConfiguration('world')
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
        ]),
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    }

    return LaunchDescription([

        world_arg,
        use_sim_time_arg,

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
