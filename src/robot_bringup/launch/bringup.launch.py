import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bringup_common import (  # noqa: E402
    build_nav2_actions,
    build_rviz_action,
    build_sim_and_bridge,
    build_slam_actions,
    default_map_path,
)


def _select_mode_actions(context, *args, **kwargs):
    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_override = LaunchConfiguration('rviz_config').perform(context).strip()

    if mode == 'slam':
        rviz_cfg = rviz_override or os.path.join(
            FindPackageShare('robot_bringup').perform(context),
            'rviz',
            'slam.rviz'
        )
        return build_slam_actions(
            use_sim_time=use_sim_time,
            slam_params_file=LaunchConfiguration('slam_params_file')
        ) + [build_rviz_action(use_sim_time, use_rviz, rviz_cfg)]

    if mode == 'navigation':
        rviz_cfg = rviz_override or os.path.join(
            FindPackageShare('robot_bringup').perform(context),
            'rviz',
            'nav2.rviz'
        )
        return build_nav2_actions(
            use_sim_time=use_sim_time,
            autostart=LaunchConfiguration('autostart'),
            params_file=LaunchConfiguration('params_file'),
            map_yaml=LaunchConfiguration('map')
        ) + [build_rviz_action(use_sim_time, use_rviz, rviz_cfg)]

    raise ValueError(f"Unsupported launch mode '{mode}'. Expected 'slam' or 'navigation'.")


def generate_launch_description():
    mode_arg = DeclareLaunchArgument(
        'mode',
        default_value='navigation',
        choices=['slam', 'navigation'],
        description='Robot bringup mode: slam or navigation (mutually exclusive)'
    )

    world_arg = DeclareLaunchArgument(
        'world',
        default_value='slam_world.sdf',
        description='World file name in robot_bringup/worlds'
    )

    map_arg = DeclareLaunchArgument(
        'map',
        default_value=default_map_path(),
        description='Full path to map YAML file for map_server (navigation mode)'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    use_camera_arg = DeclareLaunchArgument(
        'use_camera',
        default_value='true',
        description='Enable front RGB camera and ROS 2 image bridge if true'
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

    autostart_arg = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Automatically startup the Nav2 lifecycle nodes (navigation mode)'
    )

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('robot_bringup'),
            'config',
            'nav2_params.yaml'
        ]),
        description='Full path to Nav2 parameters YAML file'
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
        description='Launch RViz2 if true'
    )

    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value='',
        description='Optional RViz config path override (defaults to slam.rviz or nav2.rviz)'
    )

    return LaunchDescription([
        mode_arg,
        world_arg,
        map_arg,
        use_sim_time_arg,
        use_camera_arg,
        camera_width_arg,
        camera_height_arg,
        camera_fps_arg,
        camera_visualize_arg,
        headless_arg,
        autostart_arg,
        params_file_arg,
        slam_params_arg,
        use_rviz_arg,
        rviz_config_arg,
        *build_sim_and_bridge(
            world=LaunchConfiguration('world'),
            use_sim_time=LaunchConfiguration('use_sim_time'),
            use_camera=LaunchConfiguration('use_camera'),
            camera_width=LaunchConfiguration('camera_width'),
            camera_height=LaunchConfiguration('camera_height'),
            camera_fps=LaunchConfiguration('camera_fps'),
            camera_visualize=LaunchConfiguration('camera_visualize'),
            headless=LaunchConfiguration('headless'),
        ),
        OpaqueFunction(function=_select_mode_actions),
    ])
