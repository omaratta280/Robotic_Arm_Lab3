"""Runs the REAL pick_and_place_server.py state machine without ROS.

    python3 -m pytest -q tools/test_server_state_machine.py

rclpy, the messages and the generated action are replaced by tools/ros_stubs. A small
simulated plant plays the part of Gazebo + joint_trajectory_controller: every trajectory the
server publishes is followed by linear interpolation over time_from_start (as the Humble
JTC does for position-only points), and /joint_states is fed back at 100 Hz. The feedback
timer runs at 10 Hz like the real one.

Not covered: real DDS/action transport, Gazebo physics/PID, the ros2 action CLI.
"""
import math
import os
import sys
import threading
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)


@pytest.fixture(scope='module', autouse=True)
def stubs():
    sys.path[:0] = [os.path.join(HERE, 'ros_stubs'), os.path.join(ROOT, 'src', 'arm_autonomy')]
    yield


class Handle:
    def __init__(self, goal):
        self.request = goal
        self.feedback = []           # (t, status, distance)
        self.state = 'executing'
        self.is_cancel_requested = False

    def publish_feedback(self, fb):
        self.feedback.append((time.monotonic(), fb.status, fb.distance))

    def succeed(self):
        self.state = 'succeeded'

    def abort(self):
        self.state = 'aborted'

    def canceled(self):
        self.state = 'canceled'


class Plant:
    """Fake Gazebo + controllers."""
    def __init__(self, node, grip_stop=None):
        self.node = node
        self.q = {'joint1': 0.0, 'joint2': 0.0, 'joint3': 0.0, 'joint4': 0.0,
                  'gripper_joint': 0.0}
        self.vel = {k: 0.0 for k in self.q}
        self.moves = []              # (start_time, {joint: [(t, value), ...]})
        self.grip_stop = grip_stop   # simulate an object: closing stops here
        self.seen = {id(p): 0 for p in node.publishers}
        self.running = True
        self.publish_states = True
        self.js_cb = next(cb for t, cb in node.subscriptions if t == '/joint_states')
        (_p, self.fb_timer), = node.timers            # the 10 Hz feedback timer
        self.threads = [threading.Thread(target=self._loop, daemon=True),
                        threading.Thread(target=self._timer, daemon=True)]
        for t in self.threads:
            t.start()

    def _loop(self):
        from sensor_msgs.msg import JointState
        while self.running:
            now = time.monotonic()
            for pub in self.node.publishers:
                if not pub.topic.endswith('/joint_trajectory'):
                    continue                     # e.g. /lab3/detach (std_msgs/Empty)
                while self.seen[id(pub)] < len(pub.sent):
                    msg = pub.sent[self.seen[id(pub)]]
                    self.seen[id(pub)] += 1
                    targets = {}
                    wps = []          # piecewise-linear waypoints (t, {joint: value})
                    for pt in msg.points:
                        t = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
                        vals = dict(zip(msg.joint_names, pt.positions))
                        if 'gripper_joint' in vals and self.grip_stop is not None \
                                and vals['gripper_joint'] < self.grip_stop:
                            vals['gripper_joint'] = self.grip_stop
                        wps.append((t, vals))
                        targets = vals
                    # a new trajectory replaces the old one for its joints
                    self.moves = [(st, {j: w for j, w in m.items() if j not in targets})
                                  for st, m in self.moves]
                    self.moves.append((now, {j: [(0.0, self.q[j])] + [(t, v[j]) for t, v in wps]
                                             for j in targets}))
            new = dict(self.q)
            for start, m in self.moves:
                el = now - start
                for j, pts in m.items():
                    val = pts[-1][1]
                    for (t0, a), (t1, b) in zip(pts, pts[1:]):
                        if el < t1:
                            val = a + (b - a) * max(0.0, (el - t0) / (t1 - t0)) if t1 > t0 else b
                            break
                    new[j] = val
            self.vel = {j: (new[j] - self.q[j]) / 0.01 for j in new}
            self.q = new
            if self.publish_states:
                js = JointState()
                js.name = list(self.q)
                js.position = [self.q[n] for n in js.name]
                js.velocity = [self.vel[n] for n in js.name]
                self.js_cb(js)
            time.sleep(0.01)

    def _timer(self):
        while self.running:
            self.fb_timer()
            time.sleep(0.1)

    def stop(self):
        self.running = False
        for t in self.threads:
            t.join(timeout=1)


def make_server(verify_object=False, **params):
    import rclpy.node as stub_node
    stub_node.PARAM_OVERRIDES.clear()
    stub_node.PARAM_OVERRIDES.update({'min_move_time_s': 0.6, 'max_joint_speed': 4.0,
                                      'gripper_time_s': 0.3, 'timeout_margin_s': 3.0, **params})
    stub_node.LOG.clear()
    import rclpy
    rclpy.init()
    from arm_autonomy import pick_and_place_server as srv
    return srv, srv.PickAndPlaceServer(verify_object=verify_object)


def goal(pick, drop):
    from arm_interfaces.action import PickAndPlace
    return PickAndPlace.Goal(pick, drop)


def run(node, plant, g, cancel_after=None, drop_states_after=None):
    from rclpy.action import GoalResponse
    time.sleep(0.15)                                  # first joint states arrive
    assert node.server.goal_callback(g) == GoalResponse.ACCEPT
    h = Handle(g)
    if cancel_after is not None:
        threading.Timer(cancel_after, lambda: setattr(h, 'is_cancel_requested', True)).start()
    if drop_states_after is not None:
        threading.Timer(drop_states_after, lambda: setattr(plant, 'publish_states', False)).start()
    result = node.server.execute_callback(h)
    return h, result


PICK = (0.1, 0.0, 0.2)
DROP = (0.2, 0.1, 0.05)


def test_assignment_goal_full_sequence():
    srv, node = make_server()
    plant = Plant(node)
    try:
        h, result = run(node, plant, goal(PICK, DROP))
    finally:
        plant.stop()
    assert h.state == 'succeeded' and result.success is True
    statuses = [s for _t, s, _d in h.feedback]
    # 0 -> 1 -> 2 -> 3, each phase present, never going back
    assert [s for i, s in enumerate(statuses) if i == 0 or s != statuses[i - 1]] == [0, 1, 2, 3]
    # distance in mm; 0 while gripping / dropping; approaching phases end within 5 mm
    for phase in (0, 2):
        d = [dist for _t, s, dist in h.feedback if s == phase]
        assert d[0] > 50 and d[-1] <= 5, (phase, d[:3], d[-3:])
        assert all(isinstance(v, int) for v in d)
    assert all(dist == 0 for _t, s, dist in h.feedback if s in (1, 3))
    # final state: arm at drop pose (FK), gripper open
    from arm_autonomy.kinematics import fk
    q = tuple(plant.q[n] for n in ('joint1', 'joint2', 'joint3', 'joint4'))
    assert math.dist(fk(q), DROP) < 0.005
    assert abs(plant.q['gripper_joint'] - 0.025) < 0.001
    # exactly two arm trajectories (pick, drop) with all 4 joints on the Lab 2 topic
    arm_pub = next(p for p in node.publishers if p.topic == '/arm_controller/joint_trajectory')
    assert len(arm_pub.sent) == 2
    assert all(m.joint_names == ['joint1', 'joint2', 'joint3', 'joint4'] for m in arm_pub.sent)
    grip_pub = next(p for p in node.publishers if p.topic == '/gripper_controller/joint_trajectory')
    assert [m.points[0].positions[0] for m in grip_pub.sent] == [0.025, 0.0, 0.025]


def test_feedback_is_periodic_during_motion():
    srv, node = make_server(min_move_time_s=1.5)
    plant = Plant(node)
    try:
        h, _r = run(node, plant, goal(PICK, DROP))
    finally:
        plant.stop()
    t0 = [t for t, s, _d in h.feedback if s == 0]
    assert len(t0) >= 10                               # ~10 Hz for > 1.5 s
    gaps = [b - a for a, b in zip(t0, t0[1:])]
    assert max(gaps) < 0.35


def test_gripper_stall_is_failure():
    srv, node = make_server()
    plant = Plant(node, grip_stop=0.012)              # a 12 mm object between the fingers
    try:
        h, result = run(node, plant, goal(PICK, DROP))
    finally:
        plant.stop()
    assert result.success is False


@pytest.mark.parametrize('pick,drop', [((1.0, 0.0, 1.0), DROP), (PICK, (0.0, 0.0, 0.2)),
                                       (PICK, (0.15, 0.0, -0.01))])
def test_unreachable_or_unsafe_target_aborts_without_moving(pick, drop):
    srv, node = make_server()
    plant = Plant(node)
    try:
        h, result = run(node, plant, goal(pick, drop))
    finally:
        plant.stop()
    assert h.state == 'aborted' and result.success is False
    arm_pub = next(p for p in node.publishers if p.topic == '/arm_controller/joint_trajectory')
    # only the "hold where you are" command, no IK motion
    assert all(max(abs(v) for v in m.points[0].positions) < 1e-6 for m in arm_pub.sent)
    import rclpy.node as stub_node
    assert any('unreachable' in m for lvl, m in stub_node.LOG if lvl == 'ERROR')


def test_cancel_during_motion():
    srv, node = make_server(min_move_time_s=2.0)
    plant = Plant(node)
    try:
        h, result = run(node, plant, goal(PICK, DROP), cancel_after=0.8)
    finally:
        plant.stop()
    assert h.state == 'canceled' and result.success is False


def test_lost_joint_states_aborts():
    srv, node = make_server(min_move_time_s=3.0)
    plant = Plant(node)
    try:
        h, result = run(node, plant, goal(PICK, DROP), drop_states_after=0.8)
    finally:
        plant.stop()
    assert h.state == 'aborted' and result.success is False


def test_goal_rejected_when_not_ready_or_busy():
    from rclpy.action import GoalResponse
    srv, node = make_server()
    assert node.server.goal_callback(goal(PICK, DROP)) == GoalResponse.REJECT   # no joint states
    plant = Plant(node)
    try:
        time.sleep(0.15)
        for p in node.publishers:
            p.subscribers = 0                       # controllers not active
        assert node.server.goal_callback(goal(PICK, DROP)) == GoalResponse.REJECT
        for p in node.publishers:
            p.subscribers = 1
        assert node.server.goal_callback(goal(PICK, DROP)) == GoalResponse.ACCEPT
        assert node.server.goal_callback(goal(PICK, DROP)) == GoalResponse.REJECT   # busy
    finally:
        plant.stop()


# ---------------------------------------------------------------- MoveIt 2 mode (bonus)
class Future:
    def __init__(self, value=None, delay=0.0):
        self._value, self._t = value, time.monotonic() + delay

    def done(self):
        return time.monotonic() >= self._t

    def result(self):
        return self._value


class FakeMoveGroup:
    """Plays move_group: answers /move_action with a time-parameterised path from the
    current plant state to the joint goal (shuffled joint order + a duplicate time stamp,
    like real planners can produce), and /apply_planning_scene."""
    def __init__(self, plant_ref, fail=False):
        self.ready = True
        self.plant_ref = plant_ref
        self.fail = fail
        self.requests = []
        self.scenes = []

    def send_goal(self, goal):
        from moveit_msgs.action import MoveGroup
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        self.requests.append(goal)
        res = MoveGroup.Result()
        if self.fail:
            res.error_code.val = -1
        else:
            res.error_code.val = 1
            goal_q = {c.joint_name: c.position for c in goal.request.goal_constraints[0].joint_constraints}
            start = dict(self.plant_ref[0].q)
            names = ['joint3', 'joint1', 'joint4', 'joint2']            # not the usual order
            span = max(abs(goal_q[n] - start[n]) for n in names)
            dur = max(0.4, span / (1.0 * goal.request.max_velocity_scaling_factor) * 0.25)
            jt = JointTrajectory()
            jt.joint_names = names
            times = [dur * k / 10 for k in range(11)]
            times.insert(5, times[5])                                   # duplicate time stamp
            for t in times:
                f = t / dur
                p = JointTrajectoryPoint()
                p.positions = [start[n] + (goal_q[n] - start[n]) * f for n in names]
                p.velocities = [(goal_q[n] - start[n]) / dur for n in names]
                p.time_from_start = Duration(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)) % 1_000_000_000)
                jt.points.append(p)
            res.planned_trajectory.joint_trajectory = jt
        wrapped = type('Wrapped', (), {'result': res})()
        handle = type('Handle', (), {'accepted': True,
                                     'get_result_async': lambda _s: Future(wrapped, 0.05)})()
        return Future(handle, 0.01)

    def call(self, request):
        from moveit_msgs.srv import ApplyPlanningScene
        self.scenes.append(request)
        return Future(ApplyPlanningScene.Response(success=True), 0.01)


def moveit_setup(fail=False):
    import rclpy.action as stub_action
    import rclpy.node as stub_node
    ref = [None]
    fake = FakeMoveGroup(ref, fail=fail)
    stub_action.ActionClient.backend = fake
    stub_node._Client.backend = fake
    srv, node = make_server(use_moveit=True)
    plant = Plant(node)
    ref[0] = plant
    return fake, node, plant


def test_moveit_mode_full_sequence():
    fake, node, plant = moveit_setup()
    try:
        h, result = run(node, plant, goal(PICK, DROP))
    finally:
        plant.stop()
    assert h.state == 'succeeded' and result.success is True
    statuses = [s for _t, s, _d in h.feedback]
    assert [s for i, s in enumerate(statuses) if i == 0 or s != statuses[i - 1]] == [0, 1, 2, 3]
    # two plan-only requests for group "arm", joint goals = analytical IK solutions
    from arm_autonomy.kinematics import solve_ik
    q_pick = solve_ik(PICK)
    q_drop = solve_ik(DROP, q_pick)
    assert len(fake.requests) == 2
    for req_goal, q in zip(fake.requests, (q_pick, q_drop)):
        r = req_goal.request
        assert r.group_name == 'arm' and req_goal.planning_options.plan_only is True
        assert r.start_state.is_diff is True and 0 < r.max_velocity_scaling_factor <= 1
        jc = r.goal_constraints[0].joint_constraints
        assert [c.joint_name for c in jc] == ['joint1', 'joint2', 'joint3', 'joint4']
        assert [c.position for c in jc] == pytest.approx(list(q), abs=1e-6)
    # working plane added once, as a box under z = 0 in the world frame
    assert len(fake.scenes) == 1
    obj = fake.scenes[0].scene.world.collision_objects[0]
    assert obj.id == 'working_plane' and obj.header.frame_id == 'world'
    top = obj.primitive_poses[0].position.z + obj.primitives[0].dimensions[2] / 2
    assert -0.01 < top < 0.0
    # the MoveIt path itself is published on the Lab 2 topic (multi-point, cleaned)
    arm_pub = next(p for p in node.publishers if p.topic == '/arm_controller/joint_trajectory')
    assert len(arm_pub.sent) == 2
    for m in arm_pub.sent:
        assert m.joint_names == ['joint1', 'joint2', 'joint3', 'joint4']
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in m.points]
        assert len(times) == 11 and all(b > a for a, b in zip(times, times[1:]))
    from arm_autonomy.kinematics import fk
    q = tuple(plant.q[n] for n in ('joint1', 'joint2', 'joint3', 'joint4'))
    assert math.dist(fk(q), DROP) < 0.005


def test_moveit_planning_failure_aborts():
    fake, node, plant = moveit_setup(fail=True)
    try:
        h, result = run(node, plant, goal(PICK, DROP))
    finally:
        plant.stop()
    assert h.state == 'aborted' and result.success is False
    import rclpy.node as stub_node
    assert any('planning failed' in m for lvl, m in stub_node.LOG if lvl == 'ERROR')


def test_moveit_mode_rejects_goal_without_move_group():
    from rclpy.action import GoalResponse
    fake, node, plant = moveit_setup()
    try:
        time.sleep(0.15)
        fake.ready = False
        assert node.server.goal_callback(goal(PICK, DROP)) == GoalResponse.REJECT
        fake.ready = True
        assert node.server.goal_callback(goal(PICK, DROP)) == GoalResponse.ACCEPT
    finally:
        plant.stop()


def test_bridge_accepts_moveit_style_trajectory():
    """The cleaned multi-point MoveIt path is valid input for the serial bridge maths."""
    sys.path.insert(0, os.path.join(ROOT, 'src', 'arm_hardware'))
    from arm_hardware.servo_math import ServoCal, trajectory_to_servo_points
    fake, node, plant = moveit_setup()
    try:
        run(node, plant, goal(PICK, DROP))
    finally:
        plant.stop()
    arm_pub = next(p for p in node.publishers if p.topic == '/arm_controller/joint_trajectory')
    cals = [ServoCal('joint1'), ServoCal('joint2'), ServoCal('joint3', center=30.0),
            ServoCal('joint4', center=30.0)]
    for m in arm_pub.sent:
        pts = [(p.time_from_start.sec + p.time_from_start.nanosec * 1e-9, list(p.positions))
               for p in m.points]
        out = trajectory_to_servo_points(m.joint_names, pts, cals, [90, 90, 30, 30])
        assert len(out) == len(pts)


def test_atomic_goal_reservation():
    from rclpy.action import GoalResponse
    from concurrent.futures import ThreadPoolExecutor
    _,node=make_server(); plant=Plant(node)
    try:
        time.sleep(.15)
        barrier=threading.Barrier(8)
        def submit(_):
            barrier.wait(); return node.on_goal(goal(PICK,DROP))
        with ThreadPoolExecutor(max_workers=8) as pool: results=list(pool.map(submit,range(8)))
        assert results.count(GoalResponse.ACCEPT)==1
    finally: plant.stop()


def test_scene_failure_stops_planning():
    from moveit_msgs.srv import ApplyPlanningScene
    fake,node,plant=moveit_setup()
    fake.call=lambda req: Future(ApplyPlanningScene.Response(success=False))
    try:
        h,res=run(node,plant,goal(PICK,DROP))
        assert not res.success and h.state=='aborted' and not fake.requests
    finally: plant.stop()


def test_canceled_before_publish_is_rejected():
    _,node=make_server(); plant=Plant(node)
    try:
        time.sleep(.15); node.cancelled=True
        with pytest.raises(InterruptedError): node.move_arm((0,0,0,0))
        assert not node.arm_pub.sent
    finally: plant.stop()


def test_missing_or_unlifted_object_never_confirms_grasp():
    from arm_autonomy.kinematics import solve_ik
    _,node=make_server(verify_object=True)
    h=Handle(goal(PICK,DROP)); p=solve_ik(PICK); l=solve_ik((.1,0,.23),p,carried=True)
    node.object_pose=lambda:(0,0,0)
    with pytest.raises(RuntimeError,match='not at'): node.confirm_pick(h,p,PICK,l,(.1,0,.23))
    node.object_pose=lambda:(.1,-.024,.188)
    node.move_arm=lambda q:0
    node.wait_arm=lambda *a:None
    def fail_wait(handle,predicate,timeout,what):
        assert not predicate()
        raise RuntimeError(what)
    node.wait_until=fail_wait
    with pytest.raises(RuntimeError,match='lift'): node.confirm_pick(h,p,PICK,l,(.1,0,.23))


def test_moveit_normalization_drops_derivatives():
    from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint
    _,node=make_server(); jt=JointTrajectory(); jt.joint_names=['joint4','joint1','joint3','joint2']
    pt=JointTrajectoryPoint(); pt.positions=[.2,.1,.3,.4];pt.velocities=[1.]*4;pt.accelerations=[2.]*4;pt.time_from_start.sec=1;jt.points=[pt]
    p=node._clean_trajectory(jt).points[0]
    assert p.positions==[.1,.4,.3,.2] and not p.velocities and not p.accelerations



# ---------------------------------------------------------------- cube release at start-up
def test_cube_is_released_before_first_goal_and_reason_logged():
    """Older Fortress DetachableJoint builds ignore initial_attach and start ATTACHED: the
    server must publish /lab3/detach while idle and reject goals until it has."""
    from rclpy.action import GoalResponse
    import rclpy.node as stub_node
    _, node = make_server(verify_object=True)
    plant = Plant(node)
    try:
        node.object_pose = lambda: (0.10, -0.024, 0.188)
        time.sleep(0.15)
        node.release_sent = 0
        assert node.server.goal_callback(goal(PICK, DROP)) == GoalResponse.REJECT
        assert any('releasing the cube' in m for lvl, m in stub_node.LOG if lvl == 'WARN')
        time.sleep(3.3)                                   # 10 Hz feedback timer -> >= 30 ticks
        detach = next(p for p in node.publishers if p.topic == '/lab3/detach')
        assert len(detach.sent) >= 30
        assert node.server.goal_callback(goal(PICK, DROP)) == GoalResponse.ACCEPT
        node.busy = True                                   # while a goal runs: no detach
        n = len(detach.sent)
        time.sleep(0.5)
        assert len(detach.sent) == n
    finally:
        plant.stop()


def test_verify_object_is_a_ros_parameter():
    import rclpy.node as stub_node
    stub_node.PARAM_OVERRIDES.clear()
    stub_node.PARAM_OVERRIDES.update({'verify_object': False})
    import rclpy
    rclpy.init()
    from arm_autonomy import pick_and_place_server as srv
    assert srv.PickAndPlaceServer().verify_object is False
    stub_node.PARAM_OVERRIDES.clear()
    assert srv.PickAndPlaceServer().verify_object is True


def test_named_world_pose_and_readiness_reason():
    from types import SimpleNamespace as NS
    _,node=make_server(verify_object=True)
    assert 'joint_states' in node.readiness_reason()
    def tr(name,x,y,z):
        return NS(child_frame_id=name,transform=NS(translation=NS(x=x,y=y,z=z)))
    node.on_world_poses(NS(transforms=[tr('robot',1,2,3),tr('lab3_payload',.1,-.024,.188),tr('payload_link',0,0,0)]))
    assert node.object_pose()==pytest.approx((.1,-.024,.188))
    node.on_world_poses(NS(transforms=[tr('payload_link',0,0,0)]))
    assert node.object_pose()==pytest.approx((.1,-.024,.188))


def test_actual_server_checks_all_demo_paths_with_restored_geometry():
    from arm_autonomy.kinematics import solve_ik, JOINT_NAMES
    _,node=make_server(verify_object=True)
    node.object_pose=lambda:(.1,-.024,.188)
    q0=(0.,)*4;p=solve_ik(PICK,q0);l=solve_ik((.1,0,.23),p,carried=True);d=solve_ik(DROP,l,carried=True)
    for a,b,carried,opening in [(q0,p,False,.025),(p,l,True,0),(l,d,True,0)]:
        node.carrying=carried;node.gripper=lambda:(opening,0)
        node.validate_path(a,node._trajectory(JOINT_NAMES,b,4))


def test_full_verified_payload_cycle_mocked():
    """Model the attachment explicitly; exercise the production server, not Gazebo physics."""
    from arm_autonomy.kinematics import collision_boxes
    from rclpy.action import GoalResponse
    _,node=make_server(verify_object=True)
    plant=Plant(node)
    node.release_sent=30
    def payload():
        if node.detach_pub.sent and node.carrying and len(node.detach_pub.sent)>initial_detach:
            p=collision_boxes(node.arm_q(),0,True)[-1][0]
            return (p[0],p[1],.006)
        if node.carrying and node.attach_pub.sent:
            return collision_boxes(node.arm_q(),0,True)[-1][0]
        return (.1,-.024,.188)
    node.object_pose=payload
    try:
        time.sleep(.15)
        assert node.on_goal(goal(PICK,DROP))==GoalResponse.ACCEPT
        initial_detach=len(node.detach_pub.sent)
        h=Handle(goal(PICK,DROP)); res=node.execute(h)
        assert res.success and h.state=='succeeded'
        assert node.attach_pub.sent and len(node.detach_pub.sent)>initial_detach
        assert [s for s in dict.fromkeys(s for _,s,_ in h.feedback)]==[0,1,2,3]
    finally:
        plant.stop()


def test_rviz_cube_marker_requires_actual_fresh_pose():
    from types import SimpleNamespace as NS
    _,node=make_server(verify_object=True)
    node.publish_demo_markers()
    assert [m.id for m in node.marker_pub.sent[-1].markers]==[1,2,3,4]
    node.on_world_poses(NS(transforms=[NS(child_frame_id='lab3_payload',transform=NS(translation=NS(x=.1,y=-.024,z=.188)))]))
    node.publish_demo_markers()
    cube=next(m for m in node.marker_pub.sent[-1].markers if m.id==0)
    assert (cube.pose.position.x,cube.pose.position.y,cube.pose.position.z)==(.1,-.024,.188)
    node.object_stamp-=2.;node.publish_demo_markers()
    assert all(m.id!=0 for m in node.marker_pub.sent[-1].markers)
