"""FK / IK tests (colcon test, or: python3 -m pytest src/arm_autonomy/test)."""
import math
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from arm_autonomy.kinematics import (H, L2, L3, LE, LIMITS, IKError,  # noqa: E402
                                     approach_angle, elbow_of, fk, fk_matrix, ik_for_phi,
                                     joint_points, path_safe, pose_safe, solve_ik)

PICK = (0.1, 0.0, 0.2)      # assignment Section 4 example
DROP = (0.2, 0.1, 0.05)


def test_home_position():
    # all-zero angles: L1 vertical, L2 + L3 + gripper horizontal (assignment hint 7)
    assert math.dist(fk((0, 0, 0, 0)), (L2 + L3 + LE, 0.0, H)) < 1e-12
    assert math.isclose(H, 0.171) and math.isclose(L2 + L3 + LE, 0.308)


def test_fk_matrix_is_rigid_transform():
    T = fk_matrix((0.3, -0.4, 0.5, 0.2))
    R = [row[:3] for row in T[:3]]
    for i in range(3):
        for j in range(3):
            dot = sum(R[k][i] * R[k][j] for k in range(3))
            assert math.isclose(dot, 1.0 if i == j else 0.0, abs_tol=1e-12)
    assert T[3] == [0.0, 0.0, 0.0, 1.0]


def test_fk_matches_planar_geometry():
    rng = random.Random(1)
    for _ in range(200):
        q = [rng.uniform(lo, hi) for lo, hi in LIMITS]
        r, z, a = 0.0, H, 0.0
        for length, ang in zip((L2, L3, LE), q[1:]):
            a += ang
            r += length * math.cos(a)
            z -= length * math.sin(a)
        expect = (r * math.cos(q[0]), r * math.sin(q[0]), z)
        assert math.dist(fk(q), expect) < 1e-12


def test_positive_pitch_tips_down_and_yaw_is_ccw():
    assert fk((0, 0.3, 0, 0))[2] < H
    assert fk((0.5, 0, 0, 0))[1] > 0


def test_ik_of_fk_returns_theta():
    # assignment hint: IK(FK(theta)) should return theta (same approach angle and elbow)
    rng = random.Random(2)
    n = 0
    while n < 300:
        q = [rng.uniform(lo, hi) for lo, hi in LIMITS]
        if abs(q[2]) < 1e-3:
            continue
        q2 = ik_for_phi(fk(q), approach_angle(q), elbow_of(q), yaw=q[0])
        wrapped = [math.atan2(math.sin(a - b), math.cos(a - b)) for a, b in zip(q2, q)]
        assert max(abs(w) for w in wrapped) < 1e-9, (q, q2)
        n += 1


@pytest.mark.parametrize('target', [PICK, DROP])
def test_assignment_targets_reached_safely(target):
    q = solve_ik(target)
    assert math.dist(fk(q), target) < 1e-6
    assert pose_safe(q)
    assert path_safe((0, 0, 0, 0), q)


def test_assignment_sequence_paths_safe():
    q_pick = solve_ik(PICK, (0, 0, 0, 0))
    q_drop = solve_ik(DROP, q_pick)
    assert path_safe(q_pick, q_drop)
    # natural picking posture: gripper points steeply down at the pick pose
    assert approach_angle(q_pick) > math.radians(60)


def test_no_point_inside_base_or_plane():
    for target in (PICK, DROP):
        q = solve_ik(target)
        for p in joint_points(q)[1:]:
            assert p[2] >= 0.02
            assert not (abs(p[0]) < 0.08 and abs(p[1]) < 0.08 and p[2] < 0.091)


@pytest.mark.parametrize('target', [(1.0, 0.0, 1.0), (0.4, 0.0, 0.171), (0.0, 0.0, 0.2),
                                    (0.15, 0.0, 0.0), (float('nan'), 0.0, 0.1),
                                    (0.03, 0.0, 0.05)])
def test_unreachable_singular_or_unsafe_rejected(target):
    with pytest.raises(IKError):
        solve_ik(target)


def test_ikerror_is_valueerror():
    assert issubclass(IKError, ValueError)


def test_ik_solutions_fit_the_servo_ranges():
    # all four joints are physical servos: IK must stay inside the servo-limited joint ranges
    for target in (PICK, DROP):
        q = solve_ik(target)
        assert all(lo <= v <= hi for v, (lo, hi) in zip(q, LIMITS))
    assert LIMITS[2] == pytest.approx((math.radians(-20), math.radians(140)), abs=1e-4)


def test_workspace_sweep():
    """Many reachable points in front of the robot are solved, and every answer is exact+safe."""
    solved = 0
    for x in (0.08, 0.12, 0.16, 0.2, 0.24):
        for y in (-0.1, 0.0, 0.1):
            for z in (0.05, 0.1, 0.15, 0.2, 0.25):
                try:
                    q = solve_ik((x, y, z))
                except IKError:
                    continue
                solved += 1
                assert math.dist(fk(q), (x, y, z)) < 1e-6 and pose_safe(q)
    assert solved >= 50


def test_urdf_tool_orientation_and_fixed_transform():
    from arm_autonomy.kinematics import fk_dh_matrix, dh_matrix, matmul
    q=(.2,-.3,.4,.5)
    T=matmul(fk_dh_matrix(q),dh_matrix(0,0,0,math.pi/2))
    for actual,expected in zip(fk_matrix(q),T):
        assert actual == pytest.approx(expected,abs=1e-12)
    for actual,expected in zip(fk_matrix((0,0,0,0)),[[1,0,0,.308],[0,1,0,0],[0,0,1,.171],[0,0,0,1]]):
        assert actual == pytest.approx(expected,abs=1e-12)


def test_jacobian_finite_difference_and_redundancy():
    from arm_autonomy.kinematics import position_jacobian, position_singular
    q=(.25,-.3,0,.6)
    assert not position_singular(q)  # straight elbow but bent wrist -> rank 3
    assert position_singular((0,0,0,0))
    J=position_jacobian(q)
    for j in range(4):
        a=list(q);b=list(q);a[j]+=1e-6;b[j]-=1e-6
        for i in range(3): assert J[i][j] == pytest.approx((fk(a)[i]-fk(b)[i])/2e-6,abs=1e-8)


def test_payload_lift_and_fixture_clearance():
    from arm_autonomy.kinematics import collision_boxes, _box, _intersects
    p=solve_ik(PICK); l=solve_ik((.1,0,.23),p,carried=True);d=solve_ik(DROP,l,carried=True)
    assert path_safe(p,l,carried=True) and path_safe(l,d,carried=True)
    stand=_box((.1,-.024,0),0,0,(0,0,.091),(.01,.01,.182))
    for a,b,carried,g in [((0,0,0,0),p,False,.025),(p,l,True,0),(l,d,True,0)]:
        for k in range(101):
            q=tuple(x+(y-x)*k/100 for x,y in zip(a,b))
            boxes=collision_boxes(q,g,carried)
            assert not any(_intersects(box,stand) for box in boxes[:7])
    assert collision_boxes(l,0,True)[-1][0][2] > .21


def test_ik_cancel_and_invalid_joint_vector():
    from arm_autonomy.kinematics import within_limits
    assert not within_limits((0,0))
    with pytest.raises(InterruptedError): solve_ik(PICK,cancel=lambda:True)
    with pytest.raises(IKError): ik_for_phi(PICK,0,yaw=.5)
