"""ROS 2 -> Arduino serial bridge.

Subscribes to /arm_controller/joint_trajectory (the SAME topic the Gazebo
joint_trajectory_controller listens to), extracts joint1..joint4 BY NAME,
converts radians to servo degrees (calibration + safe limits), interpolates between
trajectory points following time_from_start, and streams "a1,a2,a3,a4\\n"
over USB serial at 115200 baud to the Arduino
(servo 1 = D9 joint1, servo 2 = D10 joint2, servo 3 = D11 joint3, servo 4 = D12 joint4).

* Partial messages are fine: a servo whose joint is not in the message keeps its angle.
* header.stamp = 0 means "start now"; a future stamp delays the start accordingly.
* Standalone timing uses a monotonic clock. Integrated mode follows controller desired state.
* Commands received before READY or after a disconnect are discarded; reissue the goal.

Run:  ros2 launch arm_hardware serial_bridge.launch.py port:=/dev/ttyACM0
      ros2 launch arm_hardware serial_bridge.launch.py dry_run:=true   (no hardware)
"""
import time
import math

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from trajectory_msgs.msg import JointTrajectory

from arm_hardware.servo_math import (ServoCal, TrajectoryPlayer, format_command,
                                     trajectory_to_servo_points, rad_to_servo_deg)

try:
    import serial  # pyserial (sudo apt install python3-serial)
except ImportError:  # allows dry_run without pyserial installed
    serial = None

FIRMWARE_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']   # order of "a1,a2,a3,a4" = D9, D10, D11, D12


class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge')
        self.declare_parameter('topic', '/arm_controller/joint_trajectory')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('dry_run', False)
        self.declare_parameter('follow_controller', False)
        self.declare_parameter('send_rate_hz', 50.0)
        self.declare_parameter('resend_period_s', 1.0)    # keep-alive even if unchanged
        self.declare_parameter('arduino_boot_wait_s', 2.0)
        self.declare_parameter('joint_names', FIRMWARE_JOINTS)
        self.declare_parameter('servo_center_deg', [90.0, 90.0, 30.0, 30.0])
        self.declare_parameter('servo_sign', [1.0, 1.0, 1.0, 1.0])
        self.declare_parameter('servo_offset_deg', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('servo_min_deg', [10.0, 10.0, 10.0, 10.0])
        self.declare_parameter('servo_max_deg', [170.0, 170.0, 170.0, 170.0])

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        names = list(g('joint_names'))
        if names != FIRMWARE_JOINTS:
            raise ValueError(f'joint_names must be {FIRMWARE_JOINTS} (firmware order D9, D10, D11, D12)')
        n = len(names)
        for key in ('servo_center_deg', 'servo_sign', 'servo_offset_deg',
                    'servo_min_deg', 'servo_max_deg'):
            if len(g(key)) != n:
                raise ValueError(f'parameter {key} must have {n} entries (one per servo)')
        self.cals = [ServoCal(names[i], float(g('servo_center_deg')[i]),
                              float(g('servo_sign')[i]), float(g('servo_offset_deg')[i]),
                              float(g('servo_min_deg')[i]), float(g('servo_max_deg')[i]))
                     for i in range(n)]

        self.topic = g('topic')
        self.port = g('port')
        self.baud = int(g('baud'))
        self.dry_run = bool(g('dry_run'))
        self.follow_controller = bool(g('follow_controller'))
        self.board_ready = self.dry_run
        self.armed = False
        self.last_controller_stamp = None
        self.last_modern_received = 0.0
        self.last_controller_received = 0.0
        self.controller_angles = None
        self.controller_fault = False
        self.boot_wait = float(g('arduino_boot_wait_s'))
        self.resend_period = float(g('resend_period_s'))
        rate = float(g('send_rate_hz'))
        if self.baud != 115200:
            raise ValueError('baud must be 115200 (firmware BAUD_RATE)')
        if not 1.0 <= rate <= 100.0 or self.boot_wait < 0 or self.resend_period <= 0:
            raise ValueError('invalid send_rate_hz / arduino_boot_wait_s / resend_period_s')

        self.player = TrajectoryPlayer([c.home() for c in self.cals])
        self.ser = None
        self.rx = b''
        self.ready_at = 0.0
        self.last_sent = None
        self.last_sent_time = 0.0
        self.last_open_attempt = -10.0
        self.ever_opened = False
        self.last_ack = 0.0

        self.create_subscription(JointTrajectory, self.topic, self.on_trajectory, 10)
        if self.follow_controller:
            from std_msgs.msg import Bool
            self.status_pub=self.create_publisher(Bool,'/lab3/bridge_ready',10)
            from control_msgs.msg import JointTrajectoryControllerState
            self.create_subscription(JointTrajectoryControllerState, '/arm_controller/controller_state', self.on_modern_controller_state, qos_profile_sensor_data)
            self.create_subscription(JointTrajectoryControllerState, '/arm_controller/controller_state', self.on_legacy_controller_state, qos_profile_sensor_data)
        self.create_timer(1.0 / rate, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

        mode = 'DRY RUN (no serial port)' if self.dry_run else f'{self.port} @ {self.baud} baud'
        self.get_logger().info(f'serial_bridge: {self.topic} -> {mode}; '
                               'servos D9/D10/D11/D12 = joint1/joint2/joint3/joint4')

    # ---- ROS callback -------------------------------------------------
    def on_trajectory(self, msg: JointTrajectory):
        if not any(c.name in msg.joint_names for c in self.cals):
            self.get_logger().debug('Trajectory has none of joint1..joint4 (e.g. gripper only); nothing to do')
            return
        if not self.board_ready or (not self.dry_run and time.monotonic() < self.ready_at):
            self.get_logger().warning('Ignoring trajectory before Arduino READY; resend once ready')
            return
        if not msg.points:
            self.armed = False
            self.player.stop()
            return
        if self.follow_controller:
            # Require valid joint/position arrays and timing before arming.
            try:
                trajectory_to_servo_points(list(msg.joint_names),[(p.time_from_start.sec+p.time_from_start.nanosec*1e-9,p.positions) for p in msg.points],self.cals,self.player.current)
                if any(n not in FIRMWARE_JOINTS for n in msg.joint_names): raise ValueError('unknown joint')
            except ValueError as exc:
                self.get_logger().error(f'Ignoring trajectory: {exc}')
                return
            if self.controller_angles is None or time.monotonic()-self.last_controller_received>0.5:
                self.get_logger().error('Ignoring trajectory: controller feedback unavailable')
                return
            if not self.armed: self.last_ack=time.monotonic()
            self.armed = True
            self.controller_fault = False
            return
        if any(p.velocities or p.accelerations for p in msg.points):
            self.get_logger().error('Ignoring standalone trajectory with derivatives; use position-only waypoints or integrated controller-follow mode')
            return
        now = time.monotonic()
        self.player.sample(now)                    # update "current" before pre-empting
        pts = [(p.time_from_start.sec + p.time_from_start.nanosec * 1e-9, list(p.positions))
               for p in msg.points]
        try:
            servo_pts = trajectory_to_servo_points(
                list(msg.joint_names), pts, self.cals, self.player.current)
        except ValueError as exc:
            self.get_logger().error(f'Ignoring trajectory: {exc}')
            return
        if not servo_pts:
            self.get_logger().warning('Trajectory has no points; ignored.')
            return

        delay = 0.0
        stamp = Time.from_msg(msg.header.stamp)
        if stamp.nanoseconds:
            # header.stamp in the future = delayed start (same rule as the controller)
            delay = (stamp - self.get_clock().now()).nanoseconds / 1e9
        if stamp.nanoseconds and delay < 0:
            self.get_logger().error('Ignoring past-dated standalone trajectory')
            return
        self.player.start(now + delay, servo_pts)
        end = servo_pts[-1]
        state = ''
        if not self.dry_run and (self.ser is None or now < self.ready_at):
            state = ' (Arduino not ready yet - will be applied when it is)'
        self.get_logger().info(
            f'Trajectory: {len(servo_pts)} point(s) -> servo '
            f'{[round(a, 1) for a in end[1]]} deg in {end[0]:.2f}s{state}')

    def on_modern_controller_state(self, msg):
        self.last_modern_received = time.monotonic()
        self.on_controller_state(msg)

    def on_legacy_controller_state(self, msg):
        # Do not mix the two streams: their delivery order can differ even when
        # published together, causing a false clock-reset fault.
        if time.monotonic() - self.last_modern_received > .5:
            self.on_controller_state(msg)

    def on_controller_state(self, msg):
        # Humble controller computes the desired setpoint using its own interpolation and simulation clock.
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if self.last_controller_stamp is not None and stamp < self.last_controller_stamp:
            self.armed = False
            self.controller_fault = True
            self.get_logger().warning('Simulation clock reset: servo stream disarmed; send a new trajectory')
        if self.last_controller_stamp == stamp and self.controller_angles is not None:
            return
        self.last_controller_stamp = stamp
        try:
            names=list(msg.joint_names)
            reference = getattr(msg, "reference", None)
            desired = list(getattr(reference, "positions", [])) or list(msg.desired.positions)
            if len(names)!=4 or set(names)!=set(FIRMWARE_JOINTS) or len(desired)!=4:
                raise ValueError('unexpected controller state')
            raw=[c.center+c.sign*math.degrees(desired[names.index(c.name)])+c.offset for c in self.cals]
            if any(not math.isfinite(a) or a<c.lo-.01 or a>c.hi+.01 for a,c in zip(raw,self.cals)):
                raise ValueError('controller setpoint outside calibrated range')
            self.controller_angles = [rad_to_servo_deg(desired[names.index(c.name)],c) for c in self.cals]
            self.last_controller_received = time.monotonic()
        except (ValueError,AttributeError) as exc:
            self.armed=False
            self.controller_fault=True
            self.controller_angles=None
            self.get_logger().error(f'Invalid controller feedback: {exc}')

    # ---- serial handling ----------------------------------------------
    def _open(self):
        now = time.monotonic()
        if self.ever_opened or now - self.last_open_attempt < 2.0:
            return
        self.last_open_attempt = now
        if serial is None:
            self.get_logger().error('pyserial missing: sudo apt install python3-serial',
                                    throttle_duration_sec=10.0)
            return
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0, write_timeout=0.5)
            self.ever_opened=True
            self.board_ready = False
            self.armed = False
            self.player.stop()
            self.ready_at = time.monotonic() + self.boot_wait   # Uno resets when the port opens
            self.last_sent = None
            self.rx = b''
            self.get_logger().info(
                f'Opened {self.port}; waiting {self.boot_wait:.1f}s for the Arduino to boot')
        except (serial.SerialException, OSError) as exc:
            self.ser = None
            self.get_logger().warning(f'Cannot open {self.port}: {exc} (retrying every 2 s)',
                                      throttle_duration_sec=10.0)

    def _close(self):
        try:
            if self.ser:
                self.ser.close()
        except Exception:  # noqa: BLE001
            pass
        self.ser = None
        self.board_ready = False
        self.armed = False
        self.player.stop()

    def _read_replies(self):
        """Drain Arduino replies; report READY and ERR lines."""
        waiting = self.ser.in_waiting
        if not waiting:
            return
        self.rx += self.ser.read(waiting)
        *lines, self.rx = self.rx.split(b'\n')
        if len(self.rx) > 256:
            self.rx = b''
        for raw in lines:
            line = raw.decode('ascii', 'replace').strip()
            if line.startswith('ERR'):
                self.get_logger().warning(f'Arduino: {line}')
                self.armed=False
                self.player.stop()
            elif line == 'READY arm_servo_firmware 115200 D9,D10,D11,D12':
                self.board_ready=True
                self.last_ack=time.monotonic()
                self.armed=False
                self.player.stop()
                self.get_logger().info(f'Arduino: {line}')
            elif line.startswith('OK '):
                self.last_ack=time.monotonic()

    def tick(self):
        now = time.monotonic()
        if self.follow_controller:
            from std_msgs.msg import Bool
            status=Bool()
            status.data=bool(self.board_ready and (self.dry_run or now>=self.ready_at) and
                             self.controller_angles is not None and not self.controller_fault and
                             now-self.last_controller_received<=.5 and
                             (self.dry_run or not self.armed or now-self.last_ack<2.5))
            self.status_pub.publish(status)
            if not self.dry_run and self.armed and now-self.last_ack>=2.5:
                self.get_logger().error('Arduino acknowledgement timeout; restart bridge after inspection')
                self._close()
        if not self.dry_run:
            if self.ser is None:
                self._open()
                return
            try:
                self._read_replies()
            except (serial.SerialException, OSError) as exc:
                self.get_logger().error(f'Serial error: {exc}; disarming')
                self._close()
                return
            if not self.board_ready or now < self.ready_at:
                return
        if self.follow_controller:
            if now-self.last_controller_received>0.5 or not self.armed or self.controller_fault:
                # Pauses hold the last physical command; after stale feedback, require a new command.
                if now-self.last_controller_received>0.5 and self.armed:
                    self.armed=False
                    self.controller_fault=True
                return
            angles=self.controller_angles
        else:
            angles=self.player.sample(now)
        data=format_command(angles) if angles is not None else None
        if data is None: return
        if self.dry_run:
            if data != self.last_sent:
                self.get_logger().info(f'[dry-run] would send {data!r}')
                self.last_sent=data
            return
        try:
            if data != self.last_sent or now-self.last_sent_time>=self.resend_period:
                self.ser.write(data)
                self.last_sent=data
                self.last_sent_time=now
        except (serial.SerialException,OSError) as exc:
            self.get_logger().error(f'Serial error: {exc}; closing port and discarding trajectory; restart bridge after inspection')
            self._close()
            self.last_sent=None

    def destroy_node(self):
        self._close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SerialBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except ValueError as exc:
        print(f'serial_bridge: configuration error: {exc}')
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
