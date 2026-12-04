import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def default_map_path():
    return os.path.join(
        os.path.expanduser('~'),
        'robot_ws',
        'maps',
        'slam_test_map_v2.yaml'
    )


def prepare_rviz_shader_overlay_dir():
    """Create an AMENT overlay so OGRE uses the patched GLSL 4.5 8-bit map shader."""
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
    return f'{overlay_root}:{orig_ament}' if orig_ament else overlay_root


def build_sim_and_bridge(
    world,
    use_sim_time,
    use_camera='true',
    camera_width='480',
    camera_height='360',
    camera_fps='30',
    camera_visualize='false',
    headless='false',
):
    simulation_launch = PathJoinSubstitution([
        FindPackageShare('robot_bringup'),
        'launch',
        'simulation.launch.py'
    ])
    use_sim_time_bool = ParameterValue(use_sim_time, value_type=bool)

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(simulation_launch),
            launch_arguments={
                'world': world,
                'use_sim_time': use_sim_time,
                'use_camera': use_camera,
                'camera_width': camera_width,
                'camera_height': camera_height,
                'camera_fps': camera_fps,
                'camera_visualize': camera_visualize,
                'headless': headless,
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
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_camera_bridge',
            arguments=[
                '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'
            ],
            parameters=[{'use_sim_time': use_sim_time_bool}],
            condition=IfCondition(use_camera),
            output='screen'
        ),
    ]


def build_slam_actions(use_sim_time, slam_params_file):
    slam_toolbox_launch = PathJoinSubstitution([
        FindPackageShare('slam_toolbox'),
        'launch',
        'online_async_launch.py'
    ])
    return [
        TimerAction(
            period=5.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(slam_toolbox_launch),
                    launch_arguments={
                        'use_sim_time': use_sim_time,
                        'slam_params_file': slam_params_file
                    }.items()
                )
            ]
        )
    ]


def build_nav2_actions(use_sim_time, autostart, params_file, map_yaml):
    use_sim_time_bool = ParameterValue(use_sim_time, value_type=bool)
    autostart_bool = ParameterValue(autostart, value_type=bool)

    localization_lifecycle_nodes = ['map_server', 'amcl']
    navigation_lifecycle_nodes = [
        'controller_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower'
    ]

    return [
        TimerAction(
            period=5.0,
            actions=[
                Node(
                    package='nav2_map_server',
                    executable='map_server',
                    name='map_server',
                    output='screen',
                    parameters=[
                        params_file,
                        {'use_sim_time': use_sim_time_bool, 'yaml_filename': map_yaml}
                    ]
                ),
                Node(
                    package='nav2_amcl',
                    executable='amcl',
                    name='amcl',
                    output='screen',
                    parameters=[params_file, {'use_sim_time': use_sim_time_bool}]
                ),
                Node(
                    package='nav2_controller',
                    executable='controller_server',
                    name='controller_server',
                    output='screen',
                    parameters=[params_file, {'use_sim_time': use_sim_time_bool}]
                ),
                Node(
                    package='nav2_planner',
                    executable='planner_server',
                    name='planner_server',
                    output='screen',
                    parameters=[params_file, {'use_sim_time': use_sim_time_bool}]
                ),
                Node(
                    package='nav2_behaviors',
                    executable='behavior_server',
                    name='behavior_server',
                    output='screen',
                    parameters=[params_file, {'use_sim_time': use_sim_time_bool}]
                ),
                Node(
                    package='nav2_bt_navigator',
                    executable='bt_navigator',
                    name='bt_navigator',
                    output='screen',
                    parameters=[params_file, {'use_sim_time': use_sim_time_bool}]
                ),
                Node(
                    package='nav2_waypoint_follower',
                    executable='waypoint_follower',
                    name='waypoint_follower',
                    output='screen',
                    parameters=[params_file, {'use_sim_time': use_sim_time_bool}]
                ),
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_localization',
                    output='screen',
                    parameters=[{
                        'use_sim_time': use_sim_time_bool,
                        'autostart': autostart_bool,
                        'node_names': localization_lifecycle_nodes
                    }]
                ),
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_navigation',
                    output='screen',
                    parameters=[{
                        'use_sim_time': use_sim_time_bool,
                        'autostart': autostart_bool,
                        'node_names': navigation_lifecycle_nodes
                    }]
                )
            ]
        )
    ]


def build_rviz_action(use_sim_time, use_rviz, rviz_config):
    def _launch_rviz(context, *args, **kwargs):
        new_ament = prepare_rviz_shader_overlay_dir()
        use_sim_time_bool = ParameterValue(use_sim_time, value_type=bool)
        cfg = rviz_config.perform(context) if hasattr(rviz_config, 'perform') else str(rviz_config)
        return [
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', cfg],
                parameters=[{'use_sim_time': use_sim_time_bool}],
                additional_env={'AMENT_PREFIX_PATH': new_ament},
                condition=IfCondition(use_rviz),
                output='screen'
            )
        ]

    return TimerAction(
        period=6.0,
        actions=[OpaqueFunction(function=_launch_rviz)]
    )
