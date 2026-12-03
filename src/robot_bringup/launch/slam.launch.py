from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    world_arg = DeclareLaunchArgument(
        'world',
        default_value='slam_world.sdf',
        description='World file name in robot_bringup/worlds'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    slam_params_arg = DeclareLaunchArgument(
        'slam_params_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('robot_bringup'),
            'config',
            'slam_params.yaml'
        ]),
        description='Full path to SLAM Toolbox parameters YAML file'
    )

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz2 for SLAM visualization'
    )

    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=PathJoinSubstitution([
            FindPackageShare('robot_bringup'),
            'rviz',
            'slam.rviz'
        ]),
        description='Full path to RViz config file'
    )

    simulation_launch = PathJoinSubstitution([
        FindPackageShare('robot_bringup'),
        'launch',
        'simulation.launch.py'
    ])

    slam_toolbox_launch = PathJoinSubstitution([
        FindPackageShare('slam_toolbox'),
        'launch',
        'online_async_launch.py'
    ])

    use_sim_time_bool = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    return LaunchDescription([
        world_arg,
        use_sim_time_arg,
        slam_params_arg,
        use_rviz_arg,
        rviz_config_arg,

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(simulation_launch),
            launch_arguments={
                'world': LaunchConfiguration('world'),
                'use_sim_time': LaunchConfiguration('use_sim_time')
            }.items()
        ),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_bridge',
            arguments=[
                '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
            ],
            parameters=[{'use_sim_time': use_sim_time_bool}],
            output='screen'
        ),

        TimerAction(
            period=5.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(slam_toolbox_launch),
                    launch_arguments={
                        'use_sim_time': LaunchConfiguration('use_sim_time'),
                        'slam_params_file': LaunchConfiguration('slam_params_file')
                    }.items()
                )
            ]
        ),

        TimerAction(
            period=6.0,
            actions=[
                Node(
                    package='rviz2',
                    executable='rviz2',
                    name='rviz2',
                    arguments=['-d', LaunchConfiguration('rviz_config')],
                    parameters=[{'use_sim_time': use_sim_time_bool}],
                    condition=IfCondition(LaunchConfiguration('use_rviz')),
                    output='screen'
                )
            ]
        )
    ])
