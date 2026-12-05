"""pick_and_place_server - ROS 2 action server /pick_and_place (arm_interfaces/action/PickAndPlace).

State machine (assignment Section 3):
  status 0  moving to object  : IK(pick_pose) -> /arm_controller/joint_trajectory,
                                feedback distance = |FK(/joint_states) - pick| in mm,
                                wait until arrived (gripper is opened first, same phase)
  status 1  gripping          : close gripper (/gripper_controller/joint_trajectory),
                                feedback distance = 0, wait until closed and confirm simulated attachment
  status 2  moving the object : IK(drop_pose) -> /arm_controller/joint_trajectory,
                                feedback distance in mm, wait until arrived
  status 3  dropping          : open gripper, feedback distance = 0, wait until open
  done                        : result success = True

Unreachable / unsafe / singular targets -> goal ABORTED with success = False (nothing moves).
Lost /joint_states, timeouts -> ABORTED, success = False, arm and gripper hold where they are.
Cancel -> CANCELED, success = False, arm and gripper hold.
Only the position of the poses is used (orientation is optional in the assignment).

Feedback is published by a 10 Hz ROS timer while a goal is active.

MoveIt 2 mode (bonus, parameter use_moveit:=true, started by lab3.launch.py use_moveit:=true):
the goal joint angles still come from the analytical IK, but the path to them is planned
by MoveIt (move_group /move_action, OMPL, collision checking against the arm itself and
the working plane, time-parameterised with the velocity/acceleration limits). The server
asks for PLAN ONLY and publishes the planned multi-point trajectory on
/arm_controller/joint_trajectory itself, so Gazebo AND the serial bridge (real servos)
execute exactly the MoveIt path.
The serial bridge (arm_hardware) also listens to /arm_controller/joint_trajectory, so the
physical joint1..joint4 servos follow every arm move automatically.
"""
import math
import threading
import time

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_interfaces.action import PickAndPlace

from arm_autonomy.kinematics import JOINT_NAMES, IKError, fk, solve_ik, path_safe, within_limits, collision_boxes, _box, _intersects

ARM_TOPIC = '/arm_controller/joint_trajectory'
GRIPPER_TOPIC = '/gripper_controller/joint_trajectory'
GRIPPER_JOINT = 'gripper_joint'

MOVING_TO_OBJECT, GRIPPING, MOVING_OBJECT, DROPPING = 0, 1, 2, 3


class PickAndPlaceServer(Node):
    def __init__(self, *, verify_object=None):
        super().__init__('pick_and_place_server')
        # true: a real simulated cube must be picked and dropped (only exists at the example
        # pick pose); false: motion-only test, any reachable pick/drop pose is accepted
        self.declare_parameter('verify_object', True)
        self.declare_parameter('arrival_tolerance_m', 0.005)    # FK distance for "arrived"
        self.declare_parameter('gripper_tolerance_m', 0.001)
        self.declare_parameter('gripper_open_m', 0.025)
        self.declare_parameter('gripper_closed_m', 0.0)
        self.declare_parameter('gripper_time_s', 1.0)
        self.declare_parameter('max_joint_speed', 0.6)          # rad/s, sets the move time
        self.declare_parameter('min_move_time_s', 2.0)
        self.declare_parameter('settle_samples', 3)              # consecutive in-tolerance checks
        self.declare_parameter('timeout_margin_s', 10.0)
        self.declare_parameter('require_bridge', False)
        self.declare_parameter('use_moveit', False)              # bonus: plan paths with MoveIt 2
        self.declare_parameter('moveit_velocity_scaling', 0.5)
        self.declare_parameter('moveit_planning_time_s', 5.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.tol = float(g('arrival_tolerance_m'))
        self.grip_tol = float(g('gripper_tolerance_m'))
        self.grip_open = float(g('gripper_open_m'))
        self.grip_closed = float(g('gripper_closed_m'))
        self.grip_time = float(g('gripper_time_s'))
        self.max_speed = float(g('max_joint_speed'))
        self.min_move = float(g('min_move_time_s'))
        self.settle = int(g('settle_samples'))
        self.margin = float(g('timeout_margin_s'))
        self.use_moveit = bool(g('use_moveit'))
        self.mv_scaling = float(g('moveit_velocity_scaling'))
        self.mv_time = float(g('moveit_planning_time_s'))

        self.lock = threading.RLock()
        self.command_lock = threading.RLock()
        self.cancelled = False
        self.executing = None
        self.verify_object = (bool(g('verify_object')) if verify_object is None
                              else verify_object)       # constructor value: offline tests only
        # The URDF sets <initial_attach>false</initial_attach>, but only recent Fortress 6.x
        # builds support that option; older ones ignore it and start with the cube welded to
        # the gripper. The server keeps sending detach while idle (a no-op when already
        # detached) and accepts no goal before it has done so, which works with both.
        self.release_sent = 0
        self.last_readiness = None
        self.require_bridge = bool(g('require_bridge'))
        self.bridge_ready = False
        self.bridge_stamp = 0.0
        self.object_position = None
        self.object_orientation = (0.,0.,0.,1.)
        self.object_stamp = 0.0
        self.carrying = False
        self.sample_id = 0
        self.busy = False
        self.positions = {}
        self.velocities = {}
        self.last_state = 0.0
        # feedback shared with the timer: (goal_handle, status, target or None)
        self.active = None

        self.arm_pub = self.create_publisher(JointTrajectory, ARM_TOPIC, 10)
        self.grip_pub = self.create_publisher(JointTrajectory, GRIPPER_TOPIC, 10)
        cb = ReentrantCallbackGroup()
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, qos_profile_sensor_data,
                                 callback_group=cb)
        if self.require_bridge:
            from std_msgs.msg import Bool
            self.create_subscription(Bool,'/lab3/bridge_ready',self.on_bridge_ready,10,callback_group=cb)
        if self.verify_object:
            from std_msgs.msg import Empty
            from geometry_msgs.msg import PoseArray
            self.attach_pub = self.create_publisher(Empty, '/lab3/attach', 10)
            self.detach_pub = self.create_publisher(Empty, '/lab3/detach', 10)
            self.create_subscription(PoseArray, '/model/lab3_payload/pose', self.on_object_pose, qos_profile_sensor_data, callback_group=cb)
            from visualization_msgs.msg import MarkerArray
            self.marker_pub = self.create_publisher(MarkerArray, "/lab3/demo_markers", 10)
            from tf2_msgs.msg import TFMessage
            self.create_subscription(TFMessage, "/world/default/dynamic_pose/info", self.on_world_poses, qos_profile_sensor_data, callback_group=cb)
        self.create_timer(0.1, self.publish_feedback, callback_group=MutuallyExclusiveCallbackGroup())
        if self.use_moveit:
            # imported only in MoveIt mode, so the basic mode works without MoveIt installed
            from moveit_msgs.action import MoveGroup
            from moveit_msgs.srv import ApplyPlanningScene
            self.move_client = ActionClient(self, MoveGroup, '/move_action', callback_group=cb)
            self.scene_client = self.create_client(ApplyPlanningScene, '/apply_planning_scene',
                                                   callback_group=cb)
            self.scene_applied = False
        self.server = ActionServer(
            self, PickAndPlace, '/pick_and_place',
            execute_callback=self.execute, goal_callback=self.on_goal,
            cancel_callback=self.on_cancel, callback_group=cb)
        mode = 'MoveIt 2 path planning (/move_action)' if self.use_moveit else 'direct joint moves'
        self.get_logger().info(f'Action server /pick_and_place ready, mode: {mode} '
                               '(waiting for /joint_states and the controllers before accepting goals)')

    # ---- inputs --------------------------------------------------------------------------
    def on_joint_states(self, msg):
        names = (*JOINT_NAMES, GRIPPER_JOINT)
        values = dict(zip(msg.name, msg.position))
        velocities = dict(zip(msg.name, msg.velocity))
        if not all(n in values and n in velocities and math.isfinite(values[n]) and math.isfinite(velocities[n]) for n in names):
            return
        with self.lock:
            self.positions = values
            self.velocities = velocities
            self.last_state = time.monotonic()
            self.sample_id += 1

    def on_bridge_ready(self,msg):
        with self.lock:
            self.bridge_ready=bool(msg.data)
            self.bridge_stamp=time.monotonic()

    def on_object_pose(self, msg):
        # Dedicated Gazebo PosePublisher emits only the top-level payload model pose.
        if len(msg.poses) != 1: return
        t=msg.poses[0].position
        if all(math.isfinite(v) for v in (t.x,t.y,t.z)):
            with self.lock:
                self.object_position=(t.x,t.y,t.z)
                self.object_orientation=self._orientation(msg.poses[0].orientation)
                self.object_stamp=time.monotonic()

    def on_world_poses(self, msg):
        # Named model poses from Fortress SceneBroadcaster, not link-local transforms.
        for tf in msg.transforms:
            if tf.child_frame_id not in ('lab3_payload', 'default::lab3_payload', '/model/lab3_payload'):
                continue
            t = tf.transform.translation
            if all(math.isfinite(v) for v in (t.x, t.y, t.z)):
                with self.lock:
                    self.object_position = (t.x, t.y, t.z)
                    self.object_orientation = self._orientation(getattr(tf.transform, "rotation", None))
                    self.object_stamp = time.monotonic()
                return

    @staticmethod
    def _orientation(q):
        if q is None: return (0.,0.,0.,1.)
        v = (q.x,q.y,q.z,q.w)
        norm = math.sqrt(sum(x*x for x in v))
        return tuple(x/norm for x in v) if math.isfinite(norm) and norm>1e-8 else (0.,0.,0.,1.)

    def publish_demo_markers(self):
        if not self.verify_object: return
        from visualization_msgs.msg import Marker, MarkerArray
        arr=MarkerArray()
        def marker(i,kind,pos,scale,color):
            m=Marker();m.header.frame_id='base_link';m.ns='lab3';m.id=i;m.type=kind;m.action=Marker.ADD
            m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,pos);m.pose.orientation.w=1.
            m.scale.x,m.scale.y,m.scale.z=map(float,scale);m.color.r,m.color.g,m.color.b,m.color.a=map(float,color)
            m.lifetime.nanosec=300000000
            arr.markers.append(m);return m
        # Target markers show the assignment's nominal tool positions. The red
        # cube is only drawn from fresh Gazebo measurement, never from FK.
        for i,pos,color,label in [(1,(.1,0.0,.2),(.1,.9,.2,.65),'PICK'),(3,(.2,.1,.05),(.1,.6,1.,.65),'DROP')]:
            marker(i,Marker.SPHERE,pos,(.014,)*3,color)
            label_m=marker(i+1,Marker.TEXT_VIEW_FACING,(pos[0],pos[1],pos[2]+.025),(.01,.01,.018),color)
            label_m.text=label
        with self.lock:
            if self.object_position is not None and time.monotonic()-self.object_stamp<1.0:
                m=marker(0,Marker.CUBE,self.object_position,(.012,.008,.012),(.95,.1,.1,1.))
                m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z,m.pose.orientation.w=self.object_orientation
        self.marker_pub.publish(arr)

    def object_pose(self):
        with self.lock:
            if self.object_position is None or time.monotonic()-self.object_stamp > 1.0:
                raise RuntimeError('no fresh Gazebo payload pose')
            return self.object_position

    def readiness_reason(self):
        with self.lock:
            if time.monotonic()-self.last_state >= 1.0 or not all(n in self.positions for n in (*JOINT_NAMES, GRIPPER_JOINT)):
                return 'missing/stale joint_states (check simulation and QoS)'
            if self.arm_pub.get_subscription_count() == 0 or self.grip_pub.get_subscription_count() == 0:
                return 'arm or gripper trajectory subscriber missing'
            if self.require_bridge and (not self.bridge_ready or time.monotonic()-self.bridge_stamp >= 1.0):
                return 'serial bridge not ready: check /lab3/bridge_ready and controller_state'
        if self.use_moveit and not self.move_client.server_is_ready():
            return 'MoveIt /move_action unavailable'
        return None

    def ready(self):
        return self.readiness_reason() is None

    def arm_q(self):
        with self.lock:
            return tuple(self.positions[n] for n in JOINT_NAMES)

    def gripper(self):
        with self.lock:
            return self.positions[GRIPPER_JOINT], self.velocities.get(GRIPPER_JOINT, 0.0)

    # ---- goal handling -------------------------------------------------------------------
    def on_goal(self, request):
        with self.lock:
            reason = None
            if self.busy or self.carrying:
                reason = 'another pick-and-place is running'
            elif not self.ready():
                reason = self.readiness_reason()
            elif self.verify_object:
                try:
                    self.object_pose()
                    if self.release_sent < 30:
                        reason = 'still releasing the cube after start-up (wait 3 s)'
                except RuntimeError:
                    reason = 'no fresh Gazebo payload pose (check /world/default/dynamic_pose/info and /model/lab3_payload/pose)'
            if reason:
                self.get_logger().warning(f'Goal rejected: {reason}')
                return GoalResponse.REJECT
            self.busy = True
            self.cancelled = False
            return GoalResponse.ACCEPT

    def on_cancel(self, request):
        with self.command_lock:
            self.cancelled = True
        return CancelResponse.ACCEPT

    def check_cancel(self):
        if self.cancelled or (self.executing is not None and self.executing.is_cancel_requested):
            raise InterruptedError('cancel requested')

    def publish_motion(self, publisher, trajectory):
        with self.command_lock:
            self.check_cancel()
            if not self.ready(): raise RuntimeError('controller or joint feedback unavailable')
            publisher.publish(trajectory)

    def validate_path(self, current, trajectory):
        stand = _box((.1,-.024,0),0,0,(0,0,.0995),(.005,.005,.199))
        for pt in trajectory.points:
            q = tuple(pt.positions)
            if not path_safe(current,q,carried=self.carrying,grip=self.gripper()[0]):
                raise RuntimeError('trajectory fails sampled collision checks')
            if self.verify_object:
                payload_world = _box(self.object_pose(),0,0,(0,0,0),(.012,.008,.012)) if not self.carrying else None
                steps=max(40, math.ceil(max(abs(a-b) for a,b in zip(current,q))/.035))
                for k in range(steps+1):
                    self.check_cancel()
                    v=tuple(a+(b-a)*k/steps for a,b in zip(current,q))
                    boxes=collision_boxes(v,self.gripper()[0],self.carrying)
                    if any(_intersects(box,stand) for box in boxes[:7]):
                        raise RuntimeError('trajectory intersects pickup pedestal')
                    if payload_world and any(_intersects(box,payload_world) for box in boxes[:7]):
                        raise RuntimeError('trajectory intersects ungrasped payload')
                    # Payload is allowed to touch its support during vertical lift-off.
                    if self.carrying and _intersects(boxes[-1],stand) and boxes[-1][0][2] < .204:
                        raise RuntimeError('payload intersects pickup pedestal')
            current=q

    # ---- outputs -------------------------------------------------------------------------
    @staticmethod
    def _trajectory(names, positions, seconds):
        msg = JointTrajectory()
        msg.joint_names = list(names)
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in positions]
        seconds = max(0.05, float(seconds))
        point.time_from_start.sec = int(seconds)
        point.time_from_start.nanosec = int(round((seconds - int(seconds)) * 1e9)) % 1_000_000_000
        msg.points = [point]
        return msg

    def move_arm(self, q):
        """Send the arm to joint angles q; returns the motion duration in seconds."""
        current = self.arm_q()
        if self.use_moveit and max(abs(a - b) for a, b in zip(q, current)) > 1e-3:
            traj = self.plan_with_moveit(q)
            if max(abs(a-b) for a,b in zip(current,self.arm_q()))>.025:
                raise RuntimeError('robot moved during planning; refusing stale trajectory')
            self.validate_path(current, traj)
            self.publish_motion(self.arm_pub, traj)
            last = traj.points[-1].time_from_start
            return last.sec + last.nanosec * 1e-9
        seconds = max(self.min_move, max(abs(a - b) for a, b in zip(q, current)) / self.max_speed)
        traj = self._trajectory(JOINT_NAMES, q, seconds)
        self.validate_path(current, traj)
        self.publish_motion(self.arm_pub, traj)
        return seconds

    # ---- MoveIt 2 (bonus) ----------------------------------------------------------------
    def _wait_future(self, future, timeout_s, what, planning_handle=None):
        end = time.monotonic() + timeout_s
        while not future.done():
            try: self.check_cancel()
            except InterruptedError:
                if planning_handle is not None:
                    planning_handle.cancel_goal_async()
                elif what == 'sending the planning request' and hasattr(future, 'add_done_callback'):
                    def cancel_late(f):
                        h=f.result()
                        if h.accepted: h.cancel_goal_async()
                    future.add_done_callback(cancel_late)
                raise
            if time.monotonic() > end or not rclpy.ok():
                if planning_handle is not None: planning_handle.cancel_goal_async()
                raise RuntimeError(f'MoveIt: no answer while {what}')
            time.sleep(0.01)
        value=future.result()
        if self.cancelled or (self.executing is not None and self.executing.is_cancel_requested):
            if planning_handle is not None: planning_handle.cancel_goal_async()
            elif what == 'sending the planning request' and value.accepted: value.cancel_goal_async()
            self.check_cancel()
        return value

    def _ensure_planning_scene(self):
        """Add the working plane (top 5 mm below z = 0) as a collision object, once."""
        if self.scene_applied and not self.verify_object:
            return
        from geometry_msgs.msg import Pose
        from moveit_msgs.msg import CollisionObject
        from moveit_msgs.srv import ApplyPlanningScene
        from shape_msgs.msg import SolidPrimitive
        if not self.scene_client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError('MoveIt: /apply_planning_scene not available; refusing to plan')
        plane = CollisionObject()
        plane.header.frame_id = 'world'
        plane.id = 'working_plane'
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [1.0, 1.0, 0.02]
        pose = Pose()
        pose.position.z = -0.015
        pose.orientation.w = 1.0
        plane.primitives = [box]
        plane.primitive_poses = [pose]
        plane.operation = CollisionObject.ADD
        req = ApplyPlanningScene.Request()
        req.scene.is_diff = True
        req.scene.robot_state.is_diff = True
        req.scene.world.collision_objects = [plane]
        if self.verify_object:
            # Add fixture and payload world object; remove payload from world when attached.
            def object_box(name, position, dimensions):
                obj=CollisionObject(); obj.header.frame_id='world'; obj.id=name
                shape=SolidPrimitive(); shape.type=SolidPrimitive.BOX; shape.dimensions=list(dimensions)
                p=Pose(); p.position.x,p.position.y,p.position.z=position; p.orientation.w=1.0
                obj.primitives=[shape]; obj.primitive_poses=[p]; obj.operation=CollisionObject.ADD
                return obj
            # Leave 2 mm clearance at the support contact for MoveIt collision padding.
            req.scene.world.collision_objects.append(object_box('pickup_fixture',(.1,-.024,.0985),(.005,.005,.197)))
            if not self.carrying:
                req.scene.world.collision_objects.append(
                    object_box('payload', self.object_pose(), (.012,.008,.012)))
            else:
                from moveit_msgs.srv import GetPlanningScene
                from moveit_msgs.msg import PlanningSceneComponents

                if not hasattr(self, 'scene_query_client'):
                    self.scene_query_client = self.create_client(
                        GetPlanningScene, '/get_planning_scene',
                        callback_group=ReentrantCallbackGroup())

                if not self.scene_query_client.wait_for_service(timeout_sec=2.0):
                    raise RuntimeError('MoveIt: get_planning_scene unavailable')

                query = GetPlanningScene.Request()
                query.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES

                current = self._wait_future(
                    self.scene_query_client.call_async(query),
                    5.0, 'checking collision objects')

                if any(obj.id == 'payload' for obj in current.scene.world.collision_objects):
                    payload = CollisionObject()
                    payload.header.frame_id = 'world'
                    payload.id = 'payload'
                    payload.operation = CollisionObject.REMOVE
                    req.scene.world.collision_objects.append(payload)
                    self.get_logger().info('MoveIt: removing world copy of carried payload')
                else:
                    self.get_logger().info('MoveIt: payload already removed; retaining attached geometry')
        res = self._wait_future(self.scene_client.call_async(req), 5.0, 'adding the working plane')
        self.scene_applied = bool(res.success)
        if not self.scene_applied: raise RuntimeError("MoveIt: planning scene update rejected")
        self.get_logger().info('MoveIt: working plane added to the planning scene'
                               if self.scene_applied else 'MoveIt: could not add the working plane')

    def plan_with_moveit(self, q):
        """Plan (plan only) a collision-free path from the current state to joint goal q."""
        from moveit_msgs.action import MoveGroup
        from moveit_msgs.msg import Constraints, JointConstraint
        self._ensure_planning_scene()
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = 'arm'
        req.num_planning_attempts = 5
        req.allowed_planning_time = self.mv_time
        req.max_velocity_scaling_factor = self.mv_scaling
        req.max_acceleration_scaling_factor = self.mv_scaling
        req.start_state.is_diff = True
        with self.lock:
            req.start_state.joint_state.name = list((*JOINT_NAMES, GRIPPER_JOINT))
            req.start_state.joint_state.position = [self.positions[n] for n in req.start_state.joint_state.name]
        target = Constraints()
        for name, value in zip(JOINT_NAMES, q):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(value)
            jc.tolerance_above = 0.001
            jc.tolerance_below = 0.001
            jc.weight = 1.0
            target.joint_constraints.append(jc)
        req.goal_constraints = [target]
        if self.verify_object and self.carrying:
            from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
            from geometry_msgs.msg import Pose
            from shape_msgs.msg import SolidPrimitive
            attached=AttachedCollisionObject(); attached.link_name='end_effector'
            attached.object.header.frame_id='end_effector'; attached.object.id='payload'
            shape=SolidPrimitive(); shape.type=SolidPrimitive.BOX; shape.dimensions=[.012,.008,.012]
            pose=Pose(); pose.position.x=.105; pose.position.y=-.024; pose.orientation.w=1.0
            attached.object.primitives=[shape]; attached.object.primitive_poses=[pose]
            attached.object.operation=CollisionObject.ADD
            attached.touch_links=['finger_left', 'finger_right', 'end_effector']
            req.start_state.attached_collision_objects=[attached]
        goal.planning_options.plan_only = True
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True

        handle = self._wait_future(self.move_client.send_goal_async(goal), 5.0,
                                   'sending the planning request')
        if not handle.accepted:
            raise RuntimeError('MoveIt: planning request rejected by move_group')
        wrapped = self._wait_future(handle.get_result_async(), self.mv_time + 10.0, 'planning', handle)
        result = wrapped.result
        if result.error_code.val != 1:                    # moveit_msgs/MoveItErrorCodes.SUCCESS
            raise RuntimeError(f'MoveIt: planning failed (MoveItErrorCodes {result.error_code.val})')
        traj = self._clean_trajectory(result.planned_trajectory.joint_trajectory)
        self.get_logger().info(f'MoveIt: planned {len(traj.points)} points, '
                               f'{traj.points[-1].time_from_start.sec + traj.points[-1].time_from_start.nanosec * 1e-9:.2f} s')
        return traj

    @staticmethod
    def _clean_trajectory(jt):
        """Joints in joint1..joint4 order, strictly increasing times, header.stamp = 0 (start now)."""
        names = list(jt.joint_names)
        if sorted(names) != sorted(JOINT_NAMES) or not jt.points:
            raise RuntimeError(f'MoveIt: unexpected trajectory joints {names}')
        order = [names.index(n) for n in JOINT_NAMES]
        out = JointTrajectory()
        out.joint_names = list(JOINT_NAMES)
        last = -1.0
        for p in jt.points:
            t = p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
            if t <= last:
                continue
            last = t
            point = JointTrajectoryPoint()
            point.positions = [float(p.positions[i]) for i in order]
            # Normalize to position-only so both Humble JTC and Arduino use linear interpolation.
            if not within_limits(point.positions): raise RuntimeError('MoveIt: invalid waypoint')
            point.time_from_start = p.time_from_start
            out.points.append(point)
        if len(out.points) < 2 and last <= 0.0:
            raise RuntimeError('MoveIt: trajectory has no duration')
        return out

    def move_gripper(self, position, _retry=True):
        if not self.use_moveit:
            self.publish_motion(self.grip_pub, self._trajectory([GRIPPER_JOINT], [position], self.grip_time))
            return self.grip_time
        from control_msgs.action import FollowJointTrajectory
        from control_msgs.msg import JointTolerance
        from action_msgs.msg import GoalStatus
        if not hasattr(self, 'grip_client'):
            self.grip_client = ActionClient(self, FollowJointTrajectory,
                '/gripper_controller/follow_joint_trajectory',
                callback_group=ReentrantCallbackGroup())
        if not self.grip_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('Gripper action unavailable')
        duration = max(2.0, self.grip_time)
        closing = position < self.grip_open - self.grip_tol

        if closing:
            self.publish_motion(
                self.arm_pub,
                self._trajectory(JOINT_NAMES, self.arm_q(), 0.5)
            )
            self.wait_until(
                self.executing,
                lambda: max(abs(self.velocities[n]) for n in JOINT_NAMES) < .04,
                4.0,
                'settling arm before gripping'
            )

        self.get_logger().info(
            f'Gripper target={position:.4f} m, measured={self.gripper()[0]:.4f} m'
        )

        last_log = [0.0]

        def report(msg):
            fb = msg.feedback
            now = time.monotonic()
            if now - last_log[0] >= 0.5 and fb.desired.positions and fb.actual.positions:
                last_log[0] = now
                self.get_logger().info(
                    f'Gripper desired={fb.desired.positions[0]:.4f} actual={fb.actual.positions[0]:.4f} m'
                )
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = self._trajectory([GRIPPER_JOINT], [position], duration)
        tol = JointTolerance()
        tol.name = GRIPPER_JOINT
        tol.position = float(self.grip_tol)
        tol.velocity = 0.0
        goal.goal_tolerance = [tol]
        goal.goal_time_tolerance.sec = 3
        with self.command_lock:
            self.check_cancel()
            if not self.ready():
                raise RuntimeError('Gripper feedback/controller unavailable')
            future = self.grip_client.send_goal_async(goal, feedback_callback=report)
        try:
            h = self._wait_future(future, 5.0, 'sending the gripper command')
        except (RuntimeError, InterruptedError):
            def cancel_late(f):
                try:
                    handle = f.result()
                    if handle.accepted:
                        handle.cancel_goal_async()
                except Exception:
                    pass
            future.add_done_callback(cancel_late)
            raise
        if not h.accepted:
            raise RuntimeError('Gripper action rejected')
        wrapped = self._wait_future(h.get_result_async(), 45.0,
                                    'gripper action result', h)
        if (wrapped.status != GoalStatus.STATUS_SUCCEEDED or
                wrapped.result.error_code != 0):
            if _retry and closing and not self.carrying and wrapped.result.error_code == -5:
                self.get_logger().warning(
                    f'Gripper timeout: target={position:.4f}, actual={self.gripper()[0]:.4f}; retrying once'
                )
                self.publish_motion(
                    self.grip_pub,
                    self._trajectory([GRIPPER_JOINT], [self.gripper()[0]], 0.5)
                )
                self.wait_until(
                    self.executing,
                    lambda: abs(self.gripper()[1]) < .003,
                    4.0,
                    'settling gripper before retry'
                )
                return self.move_gripper(position, _retry=False)

            raise RuntimeError(
                f'Gripper action failed: {wrapped.result.error_code}: '
                f'{wrapped.result.error_string}; target={position:.4f}, actual={self.gripper()[0]:.4f}'
            )
        self.get_logger().info(f'Gripper controller reached {position:.3f} m')
        return duration

    def _keep_payload_released(self):
        if not self.verify_object or self.busy or self.carrying:
            return
        if self.release_sent < 30 or self.release_sent % 10 == 0:   # 3 s, then every 1 s
            from std_msgs.msg import Empty
            self.detach_pub.publish(Empty())
        self.release_sent += 1

    def publish_feedback(self):
        self._keep_payload_released()
        # RViz demo markers temporarily disabled for runtime testing.
        if not self.busy:
            reason = self.readiness_reason()
            if reason is None and self.verify_object:
                try:
                    self.object_pose()
                    if self.release_sent < 30: reason = 'initial payload release in progress'
                except RuntimeError:
                    reason = 'waiting for Gazebo payload pose'
            state = reason or 'READY: /pick_and_place can accept a goal'
            if state != self.last_readiness:
                self.get_logger().info(state)
                self.last_readiness = state
        active = self.active
        if active is None:
            return
        handle, status, target = active
        fb = PickAndPlace.Feedback()
        fb.status = status
        if target is None or not self.ready():
            fb.distance = 0
        else:
            fb.distance = int(round(math.dist(fk(self.arm_q()), target) * 1000.0))
        try:
            handle.publish_feedback(fb)
        except Exception:  # noqa: BLE001 - goal finished between check and publish
            pass

    # ---- waiting -------------------------------------------------------------------------
    def wait_until(self, handle, reached, timeout_s, what):
        end = time.monotonic() + timeout_s
        stable = 0
        last_sample = -1
        while rclpy.ok():
            self.check_cancel()
            if not self.ready():
                raise RuntimeError('lost /joint_states or a controller')
            if self.sample_id != last_sample:
                stable = stable + 1 if reached() else 0
                last_sample = self.sample_id
            if stable >= self.settle:
                return
            if time.monotonic() > end:
                raise RuntimeError(f'timeout while {what}')
            time.sleep(0.1)
        raise RuntimeError('ROS is shutting down')

    def wait_arm(self, handle, target, q_goal, move_s, what):
        def reached():
            with self.lock:
                q=self.arm_q()
                return (math.dist(fk(q),target)<=self.tol and
                        max(abs(a-b) for a,b in zip(q,q_goal))<=.025 and
                        max(abs(self.velocities[n]) for n in JOINT_NAMES)<=.04)
        self.wait_until(handle,reached,move_s+self.margin,what)

    def wait_gripper(self, handle, goal, allow_stall, what):
        def done():
            pos,vel=self.gripper()
            return abs(pos-goal)<=self.grip_tol and abs(vel)<.003
        self.wait_until(handle,done,self.grip_time+self.margin,what)

    def confirm_pick(self, handle, q_pick, pick, q_lift, lift):
        from std_msgs.msg import Empty
        expected=collision_boxes(q_pick,0,True)[-1][0]
        before=self.object_pose()
        if math.dist(before,expected)>.008:
            raise RuntimeError('object is not at the pickup fixture')
        with self.command_lock:
            self.check_cancel()
            self.attach_pub.publish(Empty())
            self.carrying=True
        time.sleep(.25)
        duration=self.move_arm(q_lift)
        self.wait_arm(handle,lift,q_lift,duration,'verifying lift-off')
        expected=collision_boxes(q_lift,0,True)[-1][0]
        self.wait_until(handle,lambda: math.dist(self.object_pose(),expected)<.012 and self.object_pose()[2]>before[2]+.018,2.0,'confirming payload lift')

    def confirm_drop(self, handle, q_drop):
        from std_msgs.msg import Empty
        expected=collision_boxes(q_drop,0,True)[-1][0]
        self.wait_until(handle,lambda: math.dist(self.object_pose(),expected)<.012,2.0,'confirming transported object')
        with self.command_lock:
            self.check_cancel()
            self.detach_pub.publish(Empty())
        self.wait_until(handle,lambda: self.object_pose()[2]<.014 and math.hypot(self.object_pose()[0]-expected[0],self.object_pose()[1]-expected[1])<.035,4.0,'confirming released payload on plane')
        self.carrying=False

    def set_phase(self, handle, status, target):
        self.active = (handle, status, target)
        self.publish_feedback()
        names = {0: 'moving to object', 1: 'gripping', 2: 'moving object', 3: 'dropping'}
        self.get_logger().info(f'status {status}: {names[status]}')

    # ---- state machine -------------------------------------------------------------------
    def execute(self, handle):
        result = PickAndPlace.Result()
        result.success = False
        self.executing = handle
        try:
            self.check_cancel()
            req = handle.request
            pick = (req.pick_pose.position.x, req.pick_pose.position.y, req.pick_pose.position.z)
            drop = (req.drop_pose.position.x, req.drop_pose.position.y, req.drop_pose.position.z)
            self.get_logger().info(f'Goal: pick {pick} -> drop {drop} (orientation ignored)')

            # IK for both poses before anything moves: an unreachable pose aborts cleanly
            try:
                q_pick = solve_ik(pick, self.arm_q(), cancel=lambda: self.cancelled or handle.is_cancel_requested)
            except IKError as exc:
                raise IKError(f'pick_pose unreachable: {exc}') from exc
            try:
                lift = (pick[0],pick[1],pick[2]+.030)
                q_lift = solve_ik(lift,q_pick,carried=True,cancel=lambda: self.cancelled or handle.is_cancel_requested) if self.verify_object else q_pick
                q_drop = solve_ik(drop, q_lift, carried=self.verify_object,cancel=lambda: self.cancelled or handle.is_cancel_requested)
            except IKError as exc:
                raise IKError(f'drop_pose unreachable: {exc}') from exc
            fmt = lambda q: [round(math.degrees(v), 1) for v in q]  # noqa: E731
            self.get_logger().info(f'IK pick {fmt(q_pick)} deg, drop {fmt(q_drop)} deg')

            # status 0: open the gripper, move to the pick pose
            self.set_phase(handle, MOVING_TO_OBJECT, pick)
            self.move_gripper(self.grip_open)
            self.wait_gripper(handle, self.grip_open, False, 'opening the gripper')
            move_s = self.move_arm(q_pick)
            self.wait_arm(handle, pick, q_pick, move_s, 'moving to the pick pose')

            # status 1: close the gripper
            self.set_phase(handle, GRIPPING, None)
            self.move_gripper(self.grip_closed)
            self.wait_gripper(handle, self.grip_closed, False, 'closing the gripper')
            if self.verify_object: self.confirm_pick(handle,q_pick,pick,q_lift,lift)

            # status 2: move to the drop pose
            self.set_phase(handle, MOVING_OBJECT, drop)
            move_s = self.move_arm(q_drop)
            self.wait_arm(handle, drop, q_drop, move_s, 'moving to the drop pose')

            # status 3: open the gripper
            self.set_phase(handle, DROPPING, None)
            self.move_gripper(self.grip_open)
            self.wait_gripper(handle, self.grip_open, False, 'opening the gripper')

            if self.verify_object: self.confirm_drop(handle,q_drop)
            with self.command_lock:
                self.check_cancel()
                self.active = None
                handle.succeed()
            result.success = True
            self.get_logger().info('Pick-and-place verified: success = True' if self.verify_object else 'Motion-only test completed; no physical grasp verified')
        except InterruptedError:
            self.active = None
            self._hold()
            handle.canceled()
            self.get_logger().warning('Goal canceled; arm holds its position')
        except Exception as exc:  # noqa: BLE001 - every failure -> abort with success False
            self.active = None
            self._hold()
            handle.abort()
            self.get_logger().error(f'Goal aborted (success = False): {exc}')
        finally:
            self.active = None
            with self.lock:
                self.busy = False
                self.executing = None
        return result

    def _hold(self):
        """Stop where we are (used after cancel / failure)."""
        try:
            if time.monotonic()-self.last_state>=1.0:
                for pub,names in ((self.arm_pub,JOINT_NAMES),(self.grip_pub,[GRIPPER_JOINT])):
                    stop=JointTrajectory(); stop.joint_names=list(names); pub.publish(stop)
            elif all(n in self.positions for n in JOINT_NAMES):
                self.arm_pub.publish(self._trajectory(JOINT_NAMES, self.arm_q(), 0.5))
                self.grip_pub.publish(self._trajectory([GRIPPER_JOINT], [self.gripper()[0]], 0.5))
        except Exception:  # noqa: BLE001
            pass


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
