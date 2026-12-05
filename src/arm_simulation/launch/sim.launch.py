"""Gazebo Fortress + RViz2 simulation of the arm (ROS 2 Humble).

Start-up sequence (each step waits for the previous one):
  1. ign gazebo (Fortress) with the world, robot_state_publisher, /clock bridge, RViz2
  2. spawn the robot from /robot_description          (after Gazebo has had 3 s to start)
  3. joint_state_broadcaster spawner                  (after the spawn exited with code 0)
  4. arm_controller spawner                           (after the broadcaster is active)
  5. gripper_controller spawner                       (after the arm controller is active)
If any step fails, the whole launch shuts down with a clear message.

/joint_states comes ONLY from Gazebo (joint_state_broadcaster); no joint_state_publisher
is started here, so RViz2 shows exactly what Gazebo simulates.

Launch arguments:
  rviz:=true|false            start RViz2 (default true)
  gui:=true|false             Gazebo window (default true; false = server only)
  legacy_ign:=auto|true|false ros2_control plugin naming (default auto-detect)
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
                            TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import (Command, FindExecutable, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _installed(name):
    try:
        return get_package_prefix(name)
    except PackageNotFoundError:
        return None


def _first_installed(candidates):
    """ros_gz_* (current) or ros_ign_* (old Humble binaries) - both are Fortress."""
    for name in candidates:
        if _installed(name):
            return name
    return candidates[0]   # let the launch fail with a clear "package not found"


def _resolve_legacy(requested):
    """Decide which ros2_control Gazebo plugin naming the installed packages provide."""
    requested = requested.strip().lower()
    if requested in ('true', 'false'):
        return requested
    if _installed('gz_ros2_control'):
        return 'false'          # Humble >= 0.7.13: gz_ros2_control (built for Fortress)
    if _installed('ign_ros2_control'):
        return 'true'           # Humble <= 0.7.12: ign_ros2_control only
    return 'false'


def _plugin_path_env():
    """Make sure Gazebo can find the ros2_control system plugin library."""
    dirs = []
    for pkg in ('gz_ros2_control', 'ign_ros2_control'):
        prefix = _installed(pkg)
        if prefix:
            dirs.append(os.path.join(prefix, 'lib'))
    current = os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', '')
    merged = [d for d in current.split(os.pathsep) if d]
    merged += [d for d in dirs if d not in merged]
    return os.pathsep.join(merged)


def _robot_nodes(context):
    sim_pkg = FindPackageShare('arm_simulation')
    desc_pkg = FindPackageShare('arm_description')
    controllers = PathJoinSubstitution([sim_pkg, 'config', 'controllers.yaml'])
    xacro_file = PathJoinSubstitution([desc_pkg, 'urdf', 'arm.urdf.xacro'])

    legacy = _resolve_legacy(LaunchConfiguration('legacy_ign').perform(context))
    plugin_name = 'ign_ros2_control (legacy)' if legacy == 'true' else 'gz_ros2_control'

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file,
                 ' use_sim:=true', ' legacy_ign:=', legacy,
                 ' controllers_file:=', controllers]),
        value_type=str)

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               output='screen',
               parameters=[{'robot_description': robot_description,
                            'use_sim_time': True}])

    spawn_pkg = _first_installed(['ros_gz_sim', 'ros_ign_gazebo'])
    spawn_node = Node(
        package=spawn_pkg, executable='create', output='screen',
        arguments=['-world', 'default', '-topic', 'robot_description',
                   '-name', 'course_arm', '-x', '0', '-y', '0', '-z', '0'])

    jsb_spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '60'])
    arm_spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['arm_controller', '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '60'])

    gripper_spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['gripper_controller', '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '60'])

    def next_on_success(label, actions):
        def callback(event, _context):
            if event.returncode != 0:
                return [LogInfo(msg=f'[sim.launch] {label} FAILED (exit {event.returncode}). '
                                    'See README.md, Troubleshooting.'),
                        EmitEvent(event=Shutdown(reason=f'{label} failed'))]
            return [LogInfo(msg=f'[sim.launch] {label}: OK')] + actions
        return callback

    return [
        LogInfo(msg=f'[sim.launch] ros2_control Gazebo plugin: {plugin_name}'),
        rsp,
        TimerAction(period=3.0, actions=[spawn_node]),
        RegisterEventHandler(OnProcessExit(
            target_action=spawn_node,
            on_exit=next_on_success('Robot spawn', [jsb_spawner]))),
        RegisterEventHandler(OnProcessExit(
            target_action=jsb_spawner,
            on_exit=next_on_success('joint_state_broadcaster', [arm_spawner]))),
        RegisterEventHandler(OnProcessExit(
            target_action=arm_spawner,
            on_exit=next_on_success('arm_controller', [gripper_spawner]))),
        RegisterEventHandler(OnProcessExit(
            target_action=gripper_spawner,
            on_exit=next_on_success(
                'gripper_controller',
                [LogInfo(msg='[sim.launch] READY - /arm_controller and /gripper_controller '
                             'active; goals can be sent to /pick_and_place')]))),
    ]


def generate_launch_description():
    sim_pkg = FindPackageShare('arm_simulation')
    desc_pkg = FindPackageShare('arm_description')
    world = PathJoinSubstitution([sim_pkg, 'worlds', 'arm_world.sdf'])
    rviz_cfg = PathJoinSubstitution([desc_pkg, 'rviz', 'arm.rviz'])
    bridge_pkg = _first_installed(['ros_gz_bridge', 'ros_ign_bridge'])

    gui = LaunchConfiguration('gui')

    # Fortress CLI is "ign gazebo"   (-r = run immediately, -s = server only)
    gazebo = ExecuteProcess(cmd=['ign', 'gazebo', '-r', world], output='screen',
                            condition=IfCondition(gui))
    gazebo_headless = ExecuteProcess(cmd=['ign', 'gazebo', '-r', '-s', world], output='screen',
                                     condition=UnlessCondition(gui))

    # Gazebo Fortress simulation time -> ROS 2 /clock (one-way)
    clock_bridge = Node(
        package=bridge_pkg, executable='parameter_bridge', output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                   '/model/lab3_payload/pose@geometry_msgs/msg/PoseArray[ignition.msgs.Pose_V',
                   '/world/default/dynamic_pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
                   '/lab3/attach@std_msgs/msg/Empty]ignition.msgs.Empty',
                   '/lab3/detach@std_msgs/msg/Empty]ignition.msgs.Empty'])

    rviz = Node(package='rviz2', executable='rviz2', output='screen',
                arguments=['-d', rviz_cfg],
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Gazebo GUI (false = headless server)'),
        DeclareLaunchArgument('legacy_ign', default_value='auto',
                              description='auto | true (ign_ros2_control) | false (gz_ros2_control)'),
        SetEnvironmentVariable('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', _plugin_path_env()),
        gazebo, gazebo_headless, clock_bridge,
        OpaqueFunction(function=_robot_nodes),
        rviz,
    ])
