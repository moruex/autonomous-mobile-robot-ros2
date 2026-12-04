from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression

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

    use_camera_arg = DeclareLaunchArgument(
        'use_camera',
        default_value='true',
        description='Enable front RGB camera sensor in URDF if true'
    )

    camera_width_arg = DeclareLaunchArgument(
        'camera_width',
        default_value='480',
        description='Camera image width in pixels'
    )

    camera_height_arg = DeclareLaunchArgument(
        'camera_height',
        default_value='360',
        description='Camera image height in pixels'
    )

    camera_fps_arg = DeclareLaunchArgument(
        'camera_fps',
        default_value='30',
        description='Camera sensor target update rate in Hz (sim time)'
    )

    camera_visualize_arg = DeclareLaunchArgument(
        'camera_visualize',
        default_value='false',
        description='Visualize camera frustum in Gazebo GUI if true'
    )

    headless_arg = DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='Run Gazebo server headless (-s) without Gazebo GUI if true'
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
            urdf_file,
            ' use_camera:=', LaunchConfiguration('use_camera'),
            ' camera_width:=', LaunchConfiguration('camera_width'),
            ' camera_height:=', LaunchConfiguration('camera_height'),
            ' camera_fps:=', LaunchConfiguration('camera_fps'),
            ' camera_visualize:=', LaunchConfiguration('camera_visualize'),
        ]),
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    }

    gz_flags = PythonExpression([
        "'-r -s ' if '", LaunchConfiguration('headless'), "'.lower() == 'true' else '-r '"
    ])

    return LaunchDescription([

        world_arg,
        use_sim_time_arg,
        use_camera_arg,
        camera_width_arg,
        camera_height_arg,
        camera_fps_arg,
        camera_visualize_arg,
        headless_arg,

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={
                'gz_args': [gz_flags, world_file]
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
