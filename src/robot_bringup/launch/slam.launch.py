import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _prepare_rviz_shader_overlay(context, *args, **kwargs):
    overlay_root = '/tmp/rviz_rendering_overlay'
    pkg_share = os.path.join(overlay_root, 'share', 'rviz_rendering')
    pkg_index = os.path.join(overlay_root, 'share', 'ament_index', 'resource_index', 'packages')
    os.makedirs(pkg_index, exist_ok=True)
    open(os.path.join(pkg_index, 'rviz_rendering'), 'a').close()

    sys_rviz_rendering = get_package_share_directory('rviz_rendering')
    patched_frag = os.path.join(
        get_package_share_directory('robot_bringup'),
        'rviz',
        'shaders',
        'indexed_8bit_image.frag'
    )

    if not os.path.exists(pkg_share):
        os.makedirs(pkg_share, exist_ok=True)
        for entry in os.listdir(sys_rviz_rendering):
            src = os.path.join(sys_rviz_rendering, entry)
            dst = os.path.join(pkg_share, entry)
            if entry != 'ogre_media':
                os.symlink(src, dst)
        sys_ogre = os.path.join(sys_rviz_rendering, 'ogre_media')
        dst_ogre = os.path.join(pkg_share, 'ogre_media')
        os.makedirs(dst_ogre, exist_ok=True)
        for entry in os.listdir(sys_ogre):
            src = os.path.join(sys_ogre, entry)
            dst = os.path.join(dst_ogre, entry)
            if entry != 'materials':
                os.symlink(src, dst)
        sys_mat = os.path.join(sys_ogre, 'materials')
        dst_mat = os.path.join(dst_ogre, 'materials')
        os.makedirs(dst_mat, exist_ok=True)
        for entry in os.listdir(sys_mat):
            src = os.path.join(sys_mat, entry)
            dst = os.path.join(dst_mat, entry)
            if entry != 'glsl120':
                os.symlink(src, dst)
        sys_glsl = os.path.join(sys_mat, 'glsl120')
        dst_glsl = os.path.join(dst_mat, 'glsl120')
        os.makedirs(dst_glsl, exist_ok=True)
        for entry in os.listdir(sys_glsl):
            src = os.path.join(sys_glsl, entry)
            dst = os.path.join(dst_glsl, entry)
            if entry == 'indexed_8bit_image.frag':
                os.symlink(patched_frag, dst)
            else:
                os.symlink(src, dst)

    orig_ament = os.environ.get('AMENT_PREFIX_PATH', '')
    new_ament = f'{overlay_root}:{orig_ament}' if orig_ament else overlay_root
    use_sim_time_bool = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    return [
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            parameters=[{'use_sim_time': use_sim_time_bool}],
            additional_env={'AMENT_PREFIX_PATH': new_ament},
            condition=IfCondition(LaunchConfiguration('use_rviz')),
            output='screen'
        )
    ]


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
                OpaqueFunction(function=_prepare_rviz_shader_overlay)
            ]
        )
    ])
