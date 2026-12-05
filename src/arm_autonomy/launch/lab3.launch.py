"""Lab 3 demo: Gazebo Fortress + RViz2 + controllers + serial bridge + /pick_and_place server.

  ros2 launch arm_autonomy lab3.launch.py                               # no Arduino (dry run)
  ros2 launch arm_autonomy lab3.launch.py dry_run:=false port:=/dev/ttyACM0
  ros2 launch arm_autonomy lab3.launch.py hardware:=false               # simulation only
  ros2 launch arm_autonomy lab3.launch.py use_moveit:=true              # bonus: MoveIt 2 planning

Then send a goal (after "[sim.launch] READY"):
  ros2 action send_goal /pick_and_place arm_interfaces/action/PickAndPlace "{...}" --feedback
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('arm_simulation'), 'launch', 'sim.launch.py'])),
        launch_arguments={'rviz': LaunchConfiguration('rviz'),
                          'gui': LaunchConfiguration('gazebo_gui')}.items())
    bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('arm_hardware'), 'launch',
                                  'serial_bridge.launch.py'])),
        launch_arguments={'dry_run': LaunchConfiguration('dry_run'),
                          'port': LaunchConfiguration('port'), 'follow_controller': 'true'}.items(),
        condition=IfCondition(LaunchConfiguration('hardware')))
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('arm_moveit_config'), 'launch',
                                  'moveit.launch.py'])),
        condition=IfCondition(LaunchConfiguration('use_moveit')))
    server = Node(package='arm_autonomy', executable='pick_and_place_server',
                  name='pick_and_place_server', output='screen',
                  parameters=[{'require_bridge': ParameterValue(PythonExpression(["'", LaunchConfiguration('hardware'), "'.lower() == 'true' and '", LaunchConfiguration('dry_run'), "'.lower() == 'false'"]), value_type=bool),
                               'use_sim_time': True,
                               'gripper_closed_m': ParameterValue(
                                   LaunchConfiguration('gripper_closed_m'),
                                   value_type=float),
                               'verify_object': ParameterValue(LaunchConfiguration('verify_object'),
                                                               value_type=bool),
                               'use_moveit': ParameterValue(LaunchConfiguration('use_moveit'),
                                                            value_type=bool)}])
    return LaunchDescription([
        DeclareLaunchArgument('gripper_closed_m', default_value='0.0'),
        DeclareLaunchArgument('dry_run', default_value='true',
                              description='true = bridge logs servo commands, no Arduino'),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('hardware', default_value='true',
                              description='false = do not start the serial bridge'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        DeclareLaunchArgument('verify_object', default_value='true',
                              description='true = pick the simulated cube (example pick pose only); '
                                          'false = motion-only, any reachable poses'),
        DeclareLaunchArgument('use_moveit', default_value='false',
                              description='true = plan every arm move with MoveIt 2 (bonus)'),
        sim, bridge, moveit, server,
    ])
