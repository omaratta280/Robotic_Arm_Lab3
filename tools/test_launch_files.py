"""Smoke-test every launch file without ROS: import it on top of generic stand-ins for
the `launch` / `launch_ros` / `ament_index_python` APIs and call
generate_launch_description() (and sim.launch.py's OpaqueFunction).

    python3 -m pytest -q tools/test_launch_files.py

This catches syntax errors, typos in names, wrong argument wiring and missing
declared arguments. It does NOT start any process; real behaviour needs ROS 2 Humble.
"""
import glob
import importlib.util
import os
import sys
import types

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(os.path.dirname(HERE), 'src')


class Rec:
    """Records constructor arguments; any attribute/call returns another recorder."""
    def __init__(self, *args, **kwargs):
        self.args, self.kwargs = args, kwargs

    def __getattr__(self, name):
        return Rec

    def perform(self, _context):
        return 'auto'


def _stub_module(name, installed=('ros_gz_sim', 'ros_gz_bridge', 'gz_ros2_control')):
    mod = types.ModuleType(name)
    mod.__path__ = []

    def getattr_(attr):
        if attr == 'PackageNotFoundError':
            return LookupError
        if attr == 'get_package_share_directory':
            return lambda pkg: os.path.join(SRC, pkg)      # source tree == installed share
        if attr == 'get_package_prefix':
            def prefix(pkg):
                if pkg in installed:
                    return f'/opt/ros/humble'
                raise LookupError(pkg)
            return prefix
        cls = type(attr, (Rec,), {})
        setattr(mod, attr, cls)
        return cls
    mod.__getattr__ = getattr_
    return mod


@pytest.fixture(autouse=True)
def stubs(monkeypatch):
    for name in ('launch', 'launch.actions', 'launch.conditions', 'launch.event_handlers',
                 'launch.events', 'launch.substitutions', 'launch.launch_description_sources',
                 'launch_ros', 'launch_ros.actions', 'launch_ros.parameter_descriptions',
                 'launch_ros.substitutions', 'ament_index_python',
                 'ament_index_python.packages'):
        monkeypatch.setitem(sys.modules, name, _stub_module(name))


def load(path):
    spec = importlib.util.spec_from_file_location(os.path.basename(path)[:-3].replace('.', '_'), path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


LAUNCH_FILES = sorted(glob.glob(os.path.join(SRC, '*', 'launch', '*.launch.py')))


@pytest.mark.parametrize('path', LAUNCH_FILES, ids=[os.path.basename(p) for p in LAUNCH_FILES])
def test_generate_launch_description(path):
    ld = load(path).generate_launch_description()
    entities = ld.args[0]
    assert entities, 'empty LaunchDescription'


def _flatten(items):
    for it in items:
        yield it
        if isinstance(it, Rec):
            for v in list(it.args) + list(it.kwargs.values()):
                if isinstance(v, (list, tuple)):
                    yield from _flatten(v)
                elif isinstance(v, Rec):
                    yield from _flatten([v])


def test_sim_launch_robot_nodes_and_sequence():
    mod = load(os.path.join(SRC, 'arm_simulation', 'launch', 'sim.launch.py'))
    assert mod._resolve_legacy('auto') == 'false'          # gz_ros2_control installed
    assert mod._resolve_legacy('true') == 'true'
    actions = mod._robot_nodes(context=None)
    nodes = [a for a in _flatten(actions) if type(a).__name__ == 'Node']
    execs = [(n.kwargs['package'], n.kwargs['executable']) for n in nodes]
    assert ('robot_state_publisher', 'robot_state_publisher') in execs
    assert ('ros_gz_sim', 'create') in execs
    spawners = [n.kwargs['arguments'][0] for n in nodes if n.kwargs['executable'] == 'spawner']
    assert spawners == ['joint_state_broadcaster', 'arm_controller', 'gripper_controller']
    assert not any(p.startswith('joint_state_publisher') for p, _e in execs)


def test_sim_launch_legacy_detection(monkeypatch):
    monkeypatch.setitem(sys.modules, 'ament_index_python.packages',
                        _stub_module('ament_index_python.packages',
                                     installed=('ros_gz_sim', 'ros_gz_bridge', 'ign_ros2_control')))
    mod = load(os.path.join(SRC, 'arm_simulation', 'launch', 'sim.launch.py'))
    assert mod._resolve_legacy('auto') == 'true'


def test_lab3_launch_has_single_joint_state_source_and_server():
    mod = load(os.path.join(SRC, 'arm_autonomy', 'launch', 'lab3.launch.py'))
    ld = mod.generate_launch_description()
    items = list(_flatten(ld.args[0]))
    nodes = [a for a in items if type(a).__name__ == 'Node']
    pkgs = [n.kwargs['package'] for n in nodes]
    assert pkgs == ['arm_autonomy'] and nodes[0].kwargs['executable'] == 'pick_and_place_server'
    includes = [a for a in items if type(a).__name__ == 'IncludeLaunchDescription']
    assert len(includes) == 3                      # sim + serial bridge + moveit (if use_moveit)
    names = [a.args[0] for a in items if type(a).__name__ == 'DeclareLaunchArgument']
    assert {'dry_run', 'port', 'hardware', 'rviz', 'gazebo_gui'} <= set(names)


def test_moveit_launch_builds_move_group_parameters():
    mod = load(os.path.join(SRC, 'arm_moveit_config', 'launch', 'moveit.launch.py'))
    ld = mod.generate_launch_description()
    (node,) = [a for a in ld.args[0] if type(a).__name__ == 'Node']
    assert node.kwargs['package'] == 'moveit_ros_move_group'
    assert node.kwargs['executable'] == 'move_group'
    params = node.kwargs['parameters'][0]
    assert '<group name="arm">' in params['robot_description_semantic']
    assert params['robot_description_kinematics']['arm']['position_only_ik'] is True
    assert params['planning_pipelines'] == ['ompl']
    assert params['ompl']['planning_plugin'] == 'ompl_interface/OMPLPlanner'   # Humble key
    assert 'arm' in params['ompl'] and params['use_sim_time'] is True
    assert params['moveit_controller_manager'] == \
        'moveit_simple_controller_manager/MoveItSimpleControllerManager'
    assert set(params['robot_description_planning']['joint_limits']) >= {
        'joint1', 'joint2', 'joint3', 'joint4'}


def test_lab3_launch_moveit_option():
    mod = load(os.path.join(SRC, 'arm_autonomy', 'launch', 'lab3.launch.py'))
    ld = mod.generate_launch_description()
    items = list(_flatten(ld.args[0]))
    includes = [a for a in items if type(a).__name__ == 'IncludeLaunchDescription']
    assert len(includes) == 3                      # sim + bridge + moveit (conditional)
    server = [a for a in items if type(a).__name__ == 'Node'][0]
    assert 'use_moveit' in server.kwargs['parameters'][0]
