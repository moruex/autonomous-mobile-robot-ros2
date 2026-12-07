from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_params = PathJoinSubstitution([
        FindPackageShare('robot_perception'),
        'config',
        'perception_params.yaml',
    ])

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Full path to the perception parameters YAML file',
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true',
    )

    model_path_arg = DeclareLaunchArgument(
        'model_path',
        default_value='yolo11n.pt',
        description='YOLO model filename or path (resolved independent of working directory)',
    )

    device_arg = DeclareLaunchArgument(
        'device',
        default_value='cuda',
        description='Inference device: cuda or cpu',
    )

    publish_debug_image_arg = DeclareLaunchArgument(
        'publish_debug_image',
        default_value='true',
        description='Publish annotated debug image topic if true',
    )

    detector_node = Node(
        package='robot_perception',
        executable='detector_node',
        name='detector_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                ),
                'model_path': LaunchConfiguration('model_path'),
                'device': LaunchConfiguration('device'),
                'publish_debug_image': ParameterValue(
                    LaunchConfiguration('publish_debug_image'), value_type=bool
                ),
            },
        ],
    )

    return LaunchDescription([
        params_file_arg,
        use_sim_time_arg,
        model_path_arg,
        device_arg,
        publish_debug_image_arg,
        detector_node,
    ])
