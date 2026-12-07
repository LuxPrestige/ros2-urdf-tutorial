"""MoveIt 2 kinematics lab: virtual joint states only, no controllers."""
from pathlib import Path
import sys
import yaml
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

MODELS = [f'problem{i}' for i in range(1, 7)]


def setup(context):
    model = LaunchConfiguration('model').perform(context)
    root = Path(__file__).resolve().parent.parent
    urdf = root / 'urdf' / f'{model}.urdf'
    srdf = root / 'config' / f'{model}.srdf'
    rviz = root / 'rviz' / 'kinematics.rviz'
    gui = root / 'scripts' / 'kinematics_gui.py'
    kinematics = root / 'config' / 'kinematics.yaml'
    for path in (urdf, srdf, rviz, gui, kinematics):
        if not path.is_file():
            raise FileNotFoundError(path)
    robot = ET.parse(urdf).getroot()
    joints = [j for j in robot.findall('joint') if j.get('type') != 'fixed']
    description = {'robot_description': ParameterValue(urdf.read_text(), value_type=str)}
    semantic = {'robot_description_semantic': ParameterValue(srdf.read_text(), value_type=str)}
    solver = {'robot_description_kinematics': yaml.safe_load(kinematics.read_text())}
    # Use the installed Jazzy MoveIt pipeline configuration, not a hard-coded API version.
    defaults = Path(get_package_share_directory('moveit_configs_utils')) / 'default_configs'
    ompl = yaml.safe_load((defaults / 'ompl_planning.yaml').read_text())
    ompl['planner_configs'] = {'RRTConnect': {'type': 'geometric::RRTConnect', 'range': 0.0}}
    ompl['arm'] = {'planner_configs': ['RRTConnect']}
    pipelines = {'planning_pipelines': ['ompl'], 'default_planning_pipeline': 'ompl', 'ompl': ompl}
    limits = {'robot_description_planning': {'joint_limits': {
        j.get('name'): {'has_velocity_limits': True,
                        'max_velocity': float(j.find('limit').get('velocity')),
                        'has_acceleration_limits': True, 'max_acceleration': 1.0}
        for j in joints}}}
    monitor = {'allow_trajectory_execution': False, 'publish_robot_description': False,
               'publish_robot_description_semantic': True, 'publish_planning_scene': True,
               'publish_geometry_updates': True, 'publish_state_updates': True,
               'publish_transforms_updates': True}
    params = [description, semantic, solver, pipelines, limits]
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[description], output='screen'),
        Node(package='moveit_ros_move_group', executable='move_group',
             parameters=params + [monitor], output='screen'),
        ExecuteProcess(cmd=[sys.executable, str(gui), str(urdf)], output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(rviz)],
             parameters=params, output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='problem1', choices=MODELS),
        OpaqueFunction(function=setup),
    ])
