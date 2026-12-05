"""Cross-checks between the URDF/Xacro model, the kinematics module, the controllers,
the action definition and the launch files - without ROS.

    python3 -m pytest -q tools/test_model_consistency.py

The Xacro file is expanded by a small built-in subset of xacro (property, arg, macro, if,
unless) because the real xacro needs ROS. On your PC also run the real one:
    xacro src/arm_description/urdf/arm.urdf.xacro > /tmp/arm.urdf && check_urdf /tmp/arm.urdf
"""
import math
import os
import random
import re
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SRC = os.path.join(ROOT, 'src')
sys.path.insert(0, os.path.join(SRC, 'arm_autonomy'))

from arm_autonomy import kinematics as K  # noqa: E402

XNS = '{http://www.ros.org/wiki/xacro}'
XACRO = os.path.join(SRC, 'arm_description', 'urdf', 'arm.urdf.xacro')


def _num(s):
    try:
        return float(s)
    except (TypeError, ValueError):
        return s


def _fmt(v):
    return repr(float(v)) if isinstance(v, (int, float)) else str(v)


def subst(text, props, args):
    if text is None:
        return None
    text = re.sub(r'\$\(arg ([^)]+)\)', lambda m: str(args[m.group(1).strip()]), text)
    env = {k: v for k, v in vars(math).items() if not k.startswith('_')}
    env.update(props)

    def ev(m):
        return _fmt(eval(m.group(1), {'__builtins__': {}}, env))  # noqa: S307 (own source file)
    return re.sub(r'\$\{([^}]*)\}', ev, text)


def expand(elem, props, macros, args):
    out = []
    for ch in list(elem):
        tag = ch.tag
        if tag == XNS + 'property':
            props[ch.get('name')] = _num(subst(ch.get('value'), props, args))
        elif tag == XNS + 'arg':
            name = ch.get('name')
            if name not in args:
                args[name] = ch.get('default')
        elif tag == XNS + 'macro':
            macros[ch.get('name')] = (ch.get('params', '').split(), ch)
        elif tag in (XNS + 'if', XNS + 'unless'):
            truth = subst(ch.get('value'), props, args).strip().lower() in ('true', '1')
            if truth == (tag == XNS + 'if'):
                out.extend(expand(ch, props, macros, args))
        elif tag.startswith(XNS):
            name = tag[len(XNS):]
            params, definition = macros[name]
            scope = dict(props)
            for p in params:
                scope[p] = _num(subst(ch.get(p), props, args))
            out.extend(expand(definition, scope, macros, args))
        else:
            new = ET.Element(tag, {k: subst(v, props, args) for k, v in ch.attrib.items()})
            new.text = subst(ch.text, props, args)
            new.tail = None
            new.extend(expand(ch, props, macros, args))
            out.append(new)
    return out


def load_xacro(path, args):
    root = ET.parse(path).getroot()
    new = ET.Element(root.tag, {k: v for k, v in root.attrib.items() if not k.startswith('xmlns')})
    new.extend(expand(root, {'pi': math.pi}, {}, dict(args)))
    return new


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def trans(x, y, z):
    return [[1, 0, 0, x], [0, 1, 0, y], [0, 0, 1, z], [0, 0, 0, 1]]


def rot(axis, ang):
    """Rotation about a unit axis (Rodrigues)."""
    x, y, z = axis
    c, s, C = math.cos(ang), math.sin(ang), 1 - math.cos(ang)
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s, 0],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s, 0],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C, 0],
            [0, 0, 0, 1]]


def floats(s):
    return [float(v) for v in s.split()]


@pytest.fixture(scope='module', params=['false', 'true'])
def urdf(request):
    return load_xacro(XACRO, {'use_sim': request.param, 'controllers_file': '/tmp/c.yaml'})


@pytest.fixture(scope='module')
def plain():
    return load_xacro(XACRO, {'use_sim': 'false', 'controllers_file': ''})


def joints_of(u):
    return {j.get('name'): j for j in u.findall('joint')}


def chain_fk(u, q, to_link='tool_tip'):
    """FK straight from the URDF joint origins and axes (independent of kinematics.py)."""
    joints = joints_of(u)
    by_child = {j.find('child').get('link'): j for j in joints.values()}
    path, link = [], to_link
    while link in by_child:
        j = by_child[link]
        path.append(j)
        link = j.find('parent').get('link')
    T = trans(0, 0, 0)
    values = dict(zip(K.JOINT_NAMES, q))
    for j in reversed(path):
        o = j.find('origin')
        xyz = floats(o.get('xyz', '0 0 0')) if o is not None else [0, 0, 0]
        T = mat_mul(T, trans(*xyz))
        if j.get('type') in ('revolute', 'continuous'):
            T = mat_mul(T, rot(tuple(floats(j.find('axis').get('xyz'))), values.get(j.get('name'), 0.0)))
    return T[0][3], T[1][3], T[2][3]


def test_links_have_visual_collision_inertial(plain):
    for link in plain.findall('link'):
        if link.get('name') in ('tool_tip', 'world'):
            continue
        for tag in ('visual', 'collision', 'inertial'):
            assert link.find(tag) is not None, (link.get('name'), tag)
        assert float(link.find('inertial/mass').get('value')) > 0


def test_assignment_dimensions(plain):
    j = joints_of(plain)
    o = lambda n: floats(j[n].find('origin').get('xyz'))  # noqa: E731
    assert o('joint1') == pytest.approx([0, 0, 0.071])       # base 7.1 cm
    assert o('joint2') == pytest.approx([0, 0, 0.10])        # L1 10 cm
    assert o('joint3') == pytest.approx([0.128, 0, 0])       # L2 12.8 cm
    assert o('joint4') == pytest.approx([0.07, 0, 0])        # L3 7 cm
    tip = chain_fk(plain, (0, 0, 0, 0))
    j4 = chain_fk(plain, (0, 0, 0, 0), 'end_effector')
    assert math.dist(tip, j4) == pytest.approx(0.11)          # end effector 11 cm
    base = plain.find("link[@name='base_link']/collision/geometry/box").get('size')
    assert floats(base)[2] == pytest.approx(0.071)


def test_four_revolute_arm_joints_and_gripper(plain):
    j = joints_of(plain)
    rev = [n for n, e in j.items() if e.get('type') == 'revolute']
    assert rev == ['joint1', 'joint2', 'joint3', 'joint4']
    assert j['gripper_joint'].get('type') == 'prismatic'


def test_kinematics_constants_and_limits_match_urdf(plain):
    j = joints_of(plain)
    for name, (lo, hi) in zip(K.JOINT_NAMES, K.LIMITS):
        lim = j[name].find('limit')
        assert float(lim.get('lower')) == pytest.approx(lo)
        assert float(lim.get('upper')) == pytest.approx(hi)
    assert (K.BASE_H, K.L1, K.L2, K.L3, K.LE) == pytest.approx((0.071, 0.10, 0.128, 0.07, 0.11))


def test_dh_fk_equals_urdf_chain(urdf):
    rng = random.Random(3)
    for _ in range(200):
        q = [rng.uniform(lo, hi) for lo, hi in K.LIMITS]
        assert math.dist(K.fk(q), chain_fk(urdf, q)) < 1e-9


def test_closed_gripper_fingers_touch_and_open_gap(plain):
    j = joints_of(plain)
    lim = j['gripper_joint'].find('limit')
    assert float(lim.get('lower')) == 0.0 and float(lim.get('upper')) == pytest.approx(0.025)
    w = floats(plain.find("link[@name='finger_left']/visual/geometry/box").get('size'))[1]
    left_inner = floats(plain.find("link[@name='finger_left']/visual/origin").get('xyz'))[1] - w / 2
    right_inner = floats(plain.find("link[@name='finger_right']/visual/origin").get('xyz'))[1] + w / 2
    assert left_inner + floats(j['gripper_joint'].find('origin').get('xyz'))[1] == pytest.approx(
        right_inner + floats(j['finger_fixed'].find('origin').get('xyz'))[1])


def test_ros2_control_and_controllers(urdf):
    if urdf.find('ros2_control') is None:
        pytest.skip('use_sim=false has no ros2_control')
    rc = [e.get('name') for e in urdf.find('ros2_control').findall('joint')]
    assert rc == ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_joint']
    assert urdf.find("gazebo/plugin[@filename='gz_ros2_control-system']") is not None
    with open(os.path.join(SRC, 'arm_simulation', 'config', 'controllers.yaml')) as f:
        c = yaml.safe_load(f)
    assert c['arm_controller']['ros__parameters']['joints'] == list(K.JOINT_NAMES)
    assert c['gripper_controller']['ros__parameters']['joints'] == ['gripper_joint']
    types = c['controller_manager']['ros__parameters']
    assert types['arm_controller']['type'] == types['gripper_controller']['type'] == \
        'joint_trajectory_controller/JointTrajectoryController'


def test_action_definition_matches_assignment():
    with open(os.path.join(SRC, 'arm_interfaces', 'action', 'PickAndPlace.action')) as f:
        text = f.read()
    # rosidl splits an .action file only on lines that are exactly '---'
    # (the '# --- GOAL ---' comment lines from the assignment are fine)
    parts, cur = [], []
    for line in text.splitlines():
        if line == '---':
            parts.append(cur)
            cur = []
        else:
            field = re.sub(r'#.*', '', line).strip()
            if field:
                cur.append(' '.join(field.split()))
    parts.append(cur)
    assert parts == [['geometry_msgs/Pose pick_pose', 'geometry_msgs/Pose drop_pose'],
                     ['bool success'], ['int32 distance', 'int8 status']]


def test_interface_package_is_ament_cmake_with_action_deps():
    pkg = ET.parse(os.path.join(SRC, 'arm_interfaces', 'package.xml')).getroot()
    assert pkg.find('export/build_type').text == 'ament_cmake'
    assert pkg.find('member_of_group').text == 'rosidl_interface_packages'
    deps = {e.text for e in pkg if e.tag.endswith('depend')}
    assert {'geometry_msgs', 'action_msgs', 'rosidl_default_generators',
            'rosidl_default_runtime'} <= deps


def test_every_package_xml_declares_build_type():
    for name in os.listdir(SRC):
        pkg = ET.parse(os.path.join(SRC, name, 'package.xml')).getroot()
        assert pkg.find('name').text == name
        assert pkg.find('export/build_type').text in ('ament_cmake', 'ament_python')


def test_server_names_topics_and_gripper_values():
    with open(os.path.join(SRC, 'arm_autonomy', 'arm_autonomy', 'pick_and_place_server.py')) as f:
        s = f.read()
    assert "'/pick_and_place'" in s and "'/arm_controller/joint_trajectory'" in s
    assert "'/joint_states'" in s and "'/gripper_controller/joint_trajectory'" in s
    assert "('gripper_open_m', 0.025)" in s and "('gripper_closed_m', 0.0)" in s


def _firmware_arrays():
    with open(os.path.join(ROOT, 'firmware', 'arm_servo_firmware', 'arm_servo_firmware.ino')) as f:
        fw = f.read()
    arr = lambda n: [int(v) for v in re.search(n + r'\[N_SERVOS\]\s*=\s*\{([^}]*)\}', fw)  # noqa: E731
                     .group(1).split(',')]
    return fw, arr('PINS'), arr('HOME_DEG'), arr('MIN_DEG'), arr('MAX_DEG')


def test_four_physical_servos_cover_the_joint_limits():
    with open(os.path.join(SRC, 'arm_hardware', 'config', 'bridge.yaml')) as f:
        b = yaml.safe_load(f)['serial_bridge']['ros__parameters']
    assert b['joint_names'] == list(K.JOINT_NAMES)
    for k in range(4):
        lo, hi = K.LIMITS[k]
        ends = [b['servo_center_deg'][k] + b['servo_sign'][k] * math.degrees(v)
                + b['servo_offset_deg'][k] for v in (lo, hi)]
        # whole joint range fits in the servo travel (no clamping inside the URDF limits)
        assert min(ends) >= b['servo_min_deg'][k] - 0.01 and max(ends) <= b['servo_max_deg'][k] + 0.01


def test_firmware_matches_bridge():
    with open(os.path.join(SRC, 'arm_hardware', 'config', 'bridge.yaml')) as f:
        b = yaml.safe_load(f)['serial_bridge']['ros__parameters']
    fw, pins, home, lo, hi = _firmware_arrays()
    assert pins == [9, 10, 11, 12] and 'N_SERVOS = 4' in fw and 'BAUD_RATE = 115200' in fw
    assert b['baud'] == 115200
    for k in range(4):
        assert home[k] == b['servo_center_deg'][k] + b['servo_offset_deg'][k]   # HOME = joint 0
        assert lo[k] <= b['servo_min_deg'][k] and b['servo_max_deg'][k] <= hi[k]
        assert 0 <= lo[k] < hi[k] <= 180
    with open(os.path.join(SRC, 'arm_hardware', 'arm_hardware', 'serial_bridge.py')) as f:
        assert "FIRMWARE_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']" in f.read()


# ---------------------------------------------------------------- MoveIt 2 configuration
MOVEIT = os.path.join(SRC, 'arm_moveit_config', 'config')


def test_srdf_matches_urdf():
    sim = load_xacro(XACRO, {'use_sim': 'true', 'controllers_file': '/tmp/c.yaml'})
    links = {l.get('name') for l in sim.findall('link')}
    joints = joints_of(sim)
    srdf = ET.parse(os.path.join(MOVEIT, 'course_arm.srdf')).getroot()
    assert srdf.get('name') == sim.get('name') == 'course_arm'
    chain = srdf.find("group[@name='arm']/chain")
    assert chain.get('base_link') == 'base_link' and chain.get('tip_link') == 'tool_tip'
    # the chain base_link -> tool_tip contains exactly joint1..joint4 as moving joints
    by_child = {j.find('child').get('link'): j for j in joints.values()}
    link, moving = 'tool_tip', []
    while link != 'base_link':
        j = by_child[link]
        if j.get('type') != 'fixed':
            moving.append(j.get('name'))
        link = j.find('parent').get('link')
    assert moving[::-1] == list(K.JOINT_NAMES)
    assert srdf.find("group[@name='gripper']/joint").get('name') == 'gripper_joint'
    for gs in srdf.findall('group_state'):
        for j in gs.findall('joint'):
            lim = joints[j.get('name')].find('limit')
            assert float(lim.get('lower')) <= float(j.get('value')) <= float(lim.get('upper'))
    pairs = [(d.get('link1'), d.get('link2')) for d in srdf.findall('disable_collisions')]
    for a, b in pairs:
        assert a in links and b in links, (a, b)
    # every parent/child pair of links that have geometry is disabled (they touch at the joint)
    geo = {l.get('name') for l in sim.findall('link') if l.find('collision') is not None}
    for j in joints.values():
        a, b = j.find('parent').get('link'), j.find('child').get('link')
        if a in geo and b in geo:
            assert (a, b) in pairs or (b, a) in pairs, (a, b)
    # base_link / link2 CAN collide (shoulder pitched down) -> must stay enabled
    assert ('base_link', 'link2') not in pairs and ('link2', 'base_link') not in pairs


def test_moveit_yaml_files():
    with open(os.path.join(MOVEIT, 'kinematics.yaml')) as f:
        kin = yaml.safe_load(f)
    assert kin['arm']['kinematics_solver'] == 'kdl_kinematics_plugin/KDLKinematicsPlugin'
    assert kin['arm']['position_only_ik'] is True
    with open(os.path.join(MOVEIT, 'joint_limits.yaml')) as f:
        lim = yaml.safe_load(f)['joint_limits']
    for n in (*K.JOINT_NAMES, 'gripper_joint'):
        assert lim[n]['has_velocity_limits'] and lim[n]['max_velocity'] > 0
        assert lim[n]['has_acceleration_limits'] and lim[n]['max_acceleration'] > 0
    with open(os.path.join(MOVEIT, 'ompl_planning.yaml')) as f:
        ompl = yaml.safe_load(f)
    assert ompl['planning_plugin'] == 'ompl_interface/OMPLPlanner'
    assert 'AddTimeOptimalParameterization' in ompl['request_adapters']
    for cfg in ompl['arm']['planner_configs']:
        assert cfg in ompl['planner_configs']
    with open(os.path.join(MOVEIT, 'moveit_controllers.yaml')) as f:
        ctl = yaml.safe_load(f)['moveit_simple_controller_manager']
    with open(os.path.join(SRC, 'arm_simulation', 'config', 'controllers.yaml')) as f:
        ros2c = yaml.safe_load(f)
    for name in ctl['controller_names']:
        assert ctl[name]['joints'] == ros2c[name]['ros__parameters']['joints']
