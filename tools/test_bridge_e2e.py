"""End-to-end test of the ROS 2 serial bridge against the REAL firmware logic, without ROS.

    python3 -m pytest -q tools/test_bridge_e2e.py

* arm_hardware/serial_bridge.py runs unmodified, on top of the small rclpy/message
  stand-ins in tools/ros_stubs/ (the real rclpy is not needed).
* `serial.Serial` is replaced by a pipe to the firmware sketch compiled for the PC
  (same host build as tools/test_firmware_host.py), so every byte the bridge writes is
  parsed by the actual Arduino code, and the resulting Servo.write() angles are checked.
* Timing (interpolation over time_from_start, Arduino boot wait) runs in real time.

Not covered: the real ROS 2 middleware, USB/CDC driver, AVR timing, servo mechanics.
"""
import importlib
import math
import os
import shutil
import subprocess
import sys
import time
import types

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SKETCH = os.path.join(ROOT, 'firmware', 'arm_servo_firmware', 'arm_servo_firmware.ino')
HOST = os.path.join(HERE, 'firmware_host')
BIN = os.path.join(HOST, 'fw_host_e2e')


class FakeArduinoSerial:
    """pyserial-like object talking to the host-compiled firmware over pipes."""
    instances = []

    def __init__(self, port, baud, timeout=0, write_timeout=None):
        assert baud == 115200
        self.proc = subprocess.Popen([BIN], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.PIPE)
        os.set_blocking(self.proc.stdout.fileno(), False)
        os.set_blocking(self.proc.stderr.fileno(), False)
        self.written = []
        self.servo = []          # (t, pin, angle)
        self.replies = b''
        FakeArduinoSerial.instances.append(self)

    def _pump(self):
        try:
            data = os.read(self.proc.stdout.fileno(), 65536)
            self.replies += data
        except BlockingIOError:
            pass
        try:
            err = os.read(self.proc.stderr.fileno(), 65536).decode()
            for line in err.splitlines():
                if line.startswith('SERVO'):
                    _, pin, ang = line.split()
                    self.servo.append((time.monotonic(), pin, int(ang)))
        except BlockingIOError:
            pass

    @property
    def in_waiting(self):
        self._pump()
        return len(self.replies)

    def read(self, n):
        out, self.replies = self.replies[:n], self.replies[n:]
        return out

    def write(self, data):
        self.written.append((time.monotonic(), data))
        self.proc.stdin.write(data)
        self.proc.stdin.flush()

    def last_angles(self):
        self._pump()
        last = {}
        for _t, pin, ang in self.servo:
            last[pin] = ang
        return tuple(last.get(pin) for pin in ('D9', 'D10', 'D11', 'D12'))

    def close(self):
        if self.proc.poll() is None:
            self.proc.stdin.close()
            self.proc.wait(timeout=5)


@pytest.fixture(scope='module', autouse=True)
def environment():
    if not shutil.which('g++'):
        pytest.skip('g++ not installed')
    subprocess.run(['g++', '-std=c++17', '-O1', '-I', os.path.join(HOST, 'include'),
                    f'-DFIRMWARE_PATH="{SKETCH}"', os.path.join(HOST, 'main_host.cpp'), '-o', BIN],
                   check=True)
    sys.path[:0] = [os.path.join(HERE, 'ros_stubs'),
                    os.path.join(ROOT, 'src', 'arm_hardware'),
                    os.path.join(ROOT, 'src', 'arm_autonomy')]
    fake_serial = types.ModuleType('serial')
    fake_serial.Serial = FakeArduinoSerial
    fake_serial.SerialException = OSError
    sys.modules['serial'] = fake_serial
    yield
    for inst in FakeArduinoSerial.instances:
        inst.close()
    os.remove(BIN)


def make_bridge(**overrides):
    import rclpy.node as stub_node
    stub_node.PARAM_OVERRIDES.clear()
    stub_node.PARAM_OVERRIDES.update({'arduino_boot_wait_s': 0.3, **overrides})
    stub_node.LOG.clear()
    import arm_hardware.serial_bridge as sb
    importlib.reload(sb)
    node = sb.SerialBridge()
    (_topic, callback), = node.subscriptions
    (_period, tick), = node.timers
    return node, callback, tick


def run_for(tick, seconds, period=0.02):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        tick()
        time.sleep(period)


def trajectory(names, points):
    """points: [(t_seconds, [rad...]), ...] -> JointTrajectory (hand-built, e.g. multi-point)."""
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from builtin_interfaces.msg import Duration
    msg = JointTrajectory()
    msg.joint_names = list(names)
    for t, pos in points:
        p = JointTrajectoryPoint()
        p.positions = list(pos)
        p.time_from_start = Duration(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))
        msg.points.append(p)
    return msg


def make_trajectory(positions, seconds, names=('joint1', 'joint2', 'joint3', 'joint4')):
    """Build the message exactly as the Lab 3 action server does."""
    from arm_autonomy.pick_and_place_server import PickAndPlaceServer
    return PickAndPlaceServer._trajectory(list(names), positions, seconds)


CENTER = (90, 90, 30, 30)            # bridge.yaml servo_center_deg (joint angle 0)
HOME = CENTER


def servos(q):
    """Expected servo angles (rounded, clamped 10..170) for joint angles q (rad, 4 values)."""
    return tuple(min(170, max(10, round(c + math.degrees(v)))) for c, v in zip(CENTER, q))


@pytest.fixture()
def bridge():
    node, cb, tick = make_bridge()
    run_for(tick, 0.6)                  # open port + 0.3 s boot wait + first sends
    ser = FakeArduinoSerial.instances[-1]
    yield node, cb, tick, ser
    node.destroy_node()


def test_opens_port_waits_for_boot_then_sends_home(bridge):
    _node, _cb, _tick, ser = bridge
    assert ser.written, 'bridge never wrote to the Arduino'
    assert ser.written[0][1] == b'90,90,30,30\n'
    import rclpy.node as stub_node                               # bridge read + logged the boot line
    assert any('READY arm_servo_firmware 115200 D9,D10,D11,D12' in m for _l, m in stub_node.LOG)
    assert ser.last_angles() == HOME


def test_four_joint_message_moves_servos_with_timing(bridge):
    _node, cb, tick, ser = bridge
    q = [0.5, -0.3, 0.4, 0.1]
    t0 = time.monotonic()
    cb(make_trajectory(q, 1.0))
    run_for(tick, 0.5)
    mid = ser.last_angles()
    run_for(tick, 0.8)
    assert ser.last_angles() == servos(q)                       # (119, 73, 53, 36)
    # half-way through the 1 s move each servo is roughly half-way (interpolated, not a jump)
    for m, h, e in zip(mid, HOME, servos(q)):
        lo, hi = sorted((h, e))
        assert lo + 0.2 * (hi - lo) - 1 <= m <= lo + 0.8 * (hi - lo) + 1, (mid, servos(q))
    final = [t for t, d in ser.written if d == ('%d,%d,%d,%d\n' % servos(q)).encode()]
    assert final and 0.9 <= final[0] - t0 <= 1.15, final[0] - t0


def test_lab3_ik_pick_and_drop_drive_all_four_servos(bridge):
    from arm_autonomy.kinematics import solve_ik
    _node, cb, tick, ser = bridge
    q_pick = solve_ik((0.1, 0.0, 0.2))
    q_drop = solve_ik((0.2, 0.1, 0.05), q_pick)
    for q in (q_pick, q_drop):
        cb(make_trajectory(q, 0.3))
        run_for(tick, 0.6)
        assert ser.last_angles() == servos(q)
        # every IK joint angle is inside the servo travel: nothing was clamped
        assert all(10 <= round(c + math.degrees(v)) <= 170 for c, v in zip(CENTER, q))


def test_gripper_messages_do_not_move_servos(bridge):
    _node, cb, tick, ser = bridge
    cb(make_trajectory([0.025], 0.2, ['gripper_joint']))
    run_for(tick, 0.4)
    assert ser.last_angles() == HOME


def test_partial_message_keeps_other_servos(bridge):
    _node, cb, tick, ser = bridge
    cb(make_trajectory([1.0, 0.5], 0.3, ['joint1', 'joint2']))
    run_for(tick, 0.6)
    assert ser.last_angles() == servos([1.0, 0.5, 0.0, 0.0])        # (147, 119, 30, 30)
    cb(make_trajectory([0.8], 0.2, ['joint4']))
    run_for(tick, 0.5)
    assert ser.last_angles() == servos([1.0, 0.5, 0.0, 0.8])


def test_out_of_range_is_clamped_by_bridge(bridge):
    _node, cb, tick, ser = bridge
    cb(make_trajectory([3.0, -3.0, -3.0, 3.0], 0.1))
    run_for(tick, 0.3)
    assert ser.last_angles() == (170, 10, 10, 170)
    assert all(10 <= int(v) <= 170 for _t, d in ser.written for v in d.decode().strip().split(','))


def test_multi_point_trajectory_and_preemption(bridge):
    _node, cb, tick, ser = bridge
    n = len(ser.servo)
    cb(trajectory(['joint1', 'joint3'], [(0.3, [0.3, 0.6]), (0.9, [-0.3, 0.0])]))
    run_for(tick, 0.5)
    d9 = [a for _t, pin, a in ser.servo[n:] if pin == 'D9']
    d11 = [a for _t, pin, a in ser.servo[n:] if pin == 'D11']
    assert abs(max(d9) - (90 + math.degrees(0.3))) <= 1.5, max(d9)     # waypoint 1 (107)
    assert abs(max(d11) - (30 + math.degrees(0.6))) <= 1.5, max(d11)   # waypoint 1 (64)
    assert d9[-1] < max(d9)                                            # heading to waypoint 2
    cb(trajectory(['joint1', 'joint3'], [(0.2, [0.0, 0.0])]))          # pre-empts the rest
    run_for(tick, 0.4)
    assert min(a for _t, pin, a in ser.servo[n:] if pin == 'D9') > 90 - math.degrees(0.3) + 5
    assert ser.last_angles() == HOME


def test_invalid_message_rejected_servos_hold(bridge):
    _node, cb, tick, ser = bridge
    cb(trajectory(['joint1', 'joint2'], [(0.5, [0.1]), ]))         # wrong length
    cb(trajectory(['joint1', 'joint2'], [(0.5, [0.1, 0.1]), (0.4, [0.2, 0.2])]))  # time goes back
    cb(trajectory(['joint3', 'joint4'], [(0.5, [float('nan'), 0.0])]))
    run_for(tick, 0.3)
    assert ser.last_angles() == HOME
    import rclpy.node as stub_node
    assert sum(1 for lvl, m in stub_node.LOG if lvl == 'ERROR' and 'Ignoring' in m) == 3


def test_trajectory_received_during_arduino_boot_is_discarded():
    node, cb, tick = make_bridge(arduino_boot_wait_s=0.5)
    tick()                                  # opens port, Arduino "booting"
    ser = FakeArduinoSerial.instances[-1]
    q = [-0.5, 0.2, 1.0, 0.5]
    cb(make_trajectory(q, 0.2))
    run_for(tick, 0.3)
    assert not ser.written                  # nothing sent while booting
    run_for(tick, 0.5)
    assert ser.last_angles() == HOME
    cb(make_trajectory(q, 0.2))
    run_for(tick, 0.4)
    assert ser.last_angles() == servos(q)
    node.destroy_node()


def test_dry_run_needs_no_port():
    node, cb, tick = make_bridge(dry_run=True)
    n = len(FakeArduinoSerial.instances)
    cb(make_trajectory([0.0, 0.5, 0.5, 0.0], 0.1))
    run_for(tick, 0.25)
    import rclpy.node as stub_node
    assert len(FakeArduinoSerial.instances) == n
    assert any("would send b'90,119,59,30\\n'" in m for _l, m in stub_node.LOG)


def test_wrong_configuration_rejected():
    with pytest.raises(ValueError):
        make_bridge(baud=9600)
    with pytest.raises(ValueError):
        make_bridge(joint_names=['joint1', 'joint2'])                    # firmware expects 4
    with pytest.raises(ValueError):
        make_bridge(joint_names=['joint2', 'joint1', 'joint3', 'joint4'])
    with pytest.raises(ValueError):
        make_bridge(servo_min_deg=[10.0, 10.0])


def test_integrated_controller_setpoints_pause_and_reset():
    import rclpy.node as stub_node
    import arm_hardware.serial_bridge as sb
    from control_msgs.msg import JointTrajectoryControllerState
    stub_node.PARAM_OVERRIDES.clear();stub_node.PARAM_OVERRIDES.update({'follow_controller':True,'dry_run':True})
    node=sb.SerialBridge()
    def state(sec,q):
        msg=JointTrajectoryControllerState();msg.header.stamp.sec=sec;msg.joint_names=['joint4','joint1','joint3','joint2'];msg.desired.positions=[q[3],q[0],q[2],q[1]];node.on_controller_state(msg)
    state(2,[0,0,0,0]);node.on_trajectory(make_trajectory([.2,.3,.4,.5],2));state(3,[.1,.2,.3,.4]);node.tick()
    assert node.last_sent==b'96,101,47,53\n'
    old=node.last_sent
    node.last_controller_received-=1;node.tick();assert not node.armed and node.last_sent==old
    state(1,[0,0,0,0]);node.tick();assert node.controller_fault and node.last_sent==old
    node.destroy_node()


def test_new_humble_controller_state_reference():
    import rclpy.node as stub_node
    import arm_hardware.serial_bridge as sb
    from control_msgs.msg import JointTrajectoryControllerState
    from trajectory_msgs.msg import JointTrajectoryPoint
    stub_node.PARAM_OVERRIDES.clear(); stub_node.PARAM_OVERRIDES.update({'follow_controller': True, 'dry_run': True})
    node = sb.SerialBridge()
    try:
        assert {'/arm_controller/state','/arm_controller/controller_state'} <= {t for t,cb in node.subscriptions}
        msg = JointTrajectoryControllerState(); msg.header.stamp.sec = 12
        msg.joint_names = ['joint4','joint1','joint3','joint2']
        msg.reference = JointTrajectoryPoint(); msg.reference.positions = [.4,.1,.3,.2]
        node.on_controller_state(msg)
        assert node.controller_angles == pytest.approx([95.7296,101.4592,47.1887,52.9183],abs=.001)
        stamp = node.last_controller_received
        node.on_controller_state(msg)
        assert node.last_controller_received == stamp
        node.tick(); assert node.status_pub.sent[-1].data
    finally:
        node.destroy_node(); stub_node.PARAM_OVERRIDES.clear()


def test_legacy_delivery_cannot_false_trigger_clock_reset():
    import rclpy.node as stub_node
    import arm_hardware.serial_bridge as sb
    from control_msgs.msg import JointTrajectoryControllerState
    stub_node.PARAM_OVERRIDES.clear(); stub_node.PARAM_OVERRIDES.update({'follow_controller':True,'dry_run':True})
    node=sb.SerialBridge()
    try:
        msg=JointTrajectoryControllerState();msg.header.stamp.sec=3;msg.joint_names=list(sb.FIRMWARE_JOINTS);msg.desired.positions=[0.]*4
        node.on_modern_controller_state(msg)
        msg.header.stamp.sec=2;node.on_legacy_controller_state(msg)
        assert node.last_controller_stamp==3 and not node.controller_fault
    finally:
        node.destroy_node();stub_node.PARAM_OVERRIDES.clear()
