from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_model(context):
    model = LaunchConfiguration('model').perform(context)
    if model not in tuple(f"problem{i}" for i in range(1, 7)):
        raise ValueError('model must be problem1 through problem6')
    directory = Path(__file__).resolve().parent
    description = (directory / f'{model}.urdf').read_text(encoding='utf-8')
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(description, value_type=str)}],
             output='screen'),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(LaunchConfiguration('gui')), output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(directory / 'view.rviz')], output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='problem1', choices=[f'problem{i}' for i in range(1, 7)]),
        DeclareLaunchArgument('gui', default_value='true'),
        OpaqueFunction(function=launch_model),
    ])
