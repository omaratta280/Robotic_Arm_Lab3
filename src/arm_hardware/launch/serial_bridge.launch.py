"""Serial bridge alone.

  ros2 launch arm_hardware serial_bridge.launch.py port:=/dev/ttyACM0
  ros2 launch arm_hardware serial_bridge.launch.py dry_run:=true      # no Arduino
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    cfg = PathJoinSubstitution([FindPackageShare('arm_hardware'), 'config', 'bridge.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('dry_run', default_value='false'),
        DeclareLaunchArgument('follow_controller', default_value='false'),
        Node(package='arm_hardware', executable='serial_bridge', name='serial_bridge',
             output='screen',
             parameters=[cfg, {
                 'port': LaunchConfiguration('port'),
                 'follow_controller': ParameterValue(LaunchConfiguration('follow_controller'), value_type=bool),
                 'dry_run': ParameterValue(LaunchConfiguration('dry_run'), value_type=bool),
             }]),
    ])
