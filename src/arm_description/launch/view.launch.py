"""RViz2-only preview of the arm with joint sliders (NO Gazebo).

Use this to check the model. Do NOT run it together with the Gazebo simulation:
joint_state_publisher_gui and the Gazebo joint_state_broadcaster would both
publish /joint_states and fight each other.
"""
from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('arm_description')
    xacro_file = PathJoinSubstitution([pkg, 'urdf', 'arm.urdf.xacro'])
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file, ' use_sim:=false']),
        value_type=str)

    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen', parameters=[{'robot_description': robot_description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             output='screen'),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'arm.rviz'])]),
    ])
