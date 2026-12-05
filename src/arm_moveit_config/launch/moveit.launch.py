"""MoveIt 2 move_group for the Lab 3 arm (ROS 2 Humble), for use WITH the Gazebo simulation.

Start the simulation first (or use arm_autonomy lab3.launch.py use_moveit:=true, which
starts everything). move_group reads /joint_states from Gazebo (use_sim_time) and offers
the /move_action action used by the pick_and_place_server in MoveIt mode.

  ros2 launch arm_moveit_config moveit.launch.py
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _yaml(name):
    path = os.path.join(get_package_share_directory('arm_moveit_config'), 'config', name)
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)


def _text(name):
    path = os.path.join(get_package_share_directory('arm_moveit_config'), 'config', name)
    with open(path, encoding='utf-8') as f:
        return f.read()


def generate_launch_description():
    # Same model as robot_state_publisher in sim.launch.py (root link "world")
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ',
                 PathJoinSubstitution([FindPackageShare('arm_description'), 'urdf', 'arm.urdf.xacro']),
                 ' use_sim:=true controllers_file:=',
                 PathJoinSubstitution([FindPackageShare('arm_simulation'), 'config', 'controllers.yaml'])]),
        value_type=str)

    ompl = _yaml('ompl_planning.yaml')
    params = {
        'robot_description': robot_description,
        'robot_description_semantic': _text('course_arm.srdf'),
        'robot_description_kinematics': _yaml('kinematics.yaml'),
        'robot_description_planning': _yaml('joint_limits.yaml'),
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl': ompl,
        'publish_robot_description_semantic': True,
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
        'monitor_dynamics': False,
        'trajectory_execution.allowed_execution_duration_scaling': 1.5,
        'trajectory_execution.allowed_goal_duration_margin': 1.0,
        'trajectory_execution.allowed_start_tolerance': 0.05,
        'use_sim_time': True,
    }
    params.update(_yaml('moveit_controllers.yaml'))

    move_group = Node(package='moveit_ros_move_group', executable='move_group',
                      output='screen', parameters=[params])
    return LaunchDescription([move_group])
