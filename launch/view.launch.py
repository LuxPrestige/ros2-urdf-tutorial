
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_model(context):
    model = LaunchConfiguration('model').perform(context)

    valid_models = [f'problem{i}' for i in range(1, 7)]

    if model not in valid_models:
        raise ValueError(
            f'Invalid model: {model}. '
            f'Available models: {valid_models}'
        )

    # Project root directory
    project_dir = Path(__file__).resolve().parent.parent

    # URDF and RViz configuration paths
    urdf_path = project_dir / 'urdf' / f'{model}.urdf'
    rviz_path = project_dir / 'rviz' / 'view.rviz'

    # Validate file paths
    if not urdf_path.is_file():
        raise FileNotFoundError(f'URDF not found: {urdf_path}')

    if not rviz_path.is_file():
        raise FileNotFoundError(f'RViz config not found: {rviz_path}')

    # Load URDF
    robot_description = urdf_path.read_text(encoding='utf-8')

    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': ParameterValue(
                    robot_description,
                    value_type=str
                )
            }],
            output='screen'
        ),

        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            condition=IfCondition(LaunchConfiguration('gui')),
            output='screen'
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', str(rviz_path)],
            output='screen'
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'model',
            default_value='problem1',
            choices=[f'problem{i}' for i in range(1, 7)],
            description='Robot model to visualize'
        ),

        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Enable joint state publisher GUI'
        ),

        OpaqueFunction(function=launch_model)
    ])
