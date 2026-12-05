"""Unit tests for the pure servo maths (run: python3 -m pytest ros2_ws/src/arm_hardware/test)."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from arm_hardware.servo_math import (ServoCal, TrajectoryPlayer, format_command,  # noqa: E402
                                     rad_to_servo_deg, trajectory_to_servo_points)

CAL1 = ServoCal('joint1')
CAL2 = ServoCal('joint2')


def test_zero_is_center():
    assert rad_to_servo_deg(0.0, CAL1) == 90.0


def test_conversion_and_sign_offset():
    assert math.isclose(rad_to_servo_deg(math.pi / 4, CAL1), 135.0)
    flipped = ServoCal('j', sign=-1.0, offset=5.0)
    assert math.isclose(rad_to_servo_deg(math.pi / 4, flipped), 90 - 45 + 5)


def test_clamping():
    assert rad_to_servo_deg(10.0, CAL1) == 170.0
    assert rad_to_servo_deg(-10.0, CAL1) == 10.0


def test_non_finite_rejected():
    for bad in (float('nan'), float('inf')):
        try:
            rad_to_servo_deg(bad, CAL1)
        except ValueError:
            continue
        raise AssertionError('expected ValueError')


def test_extract_by_name_not_position():
    # message lists joints in a different order and with extra joints
    names = ['joint4', 'joint2', 'joint1', 'joint3']
    pts = [(2.0, [0.1, math.pi / 2, -math.pi / 4, 0.3])]
    out = trajectory_to_servo_points(names, pts, [CAL1, CAL2], [90.0, 90.0])
    t, angles = out[0]
    assert t == 2.0
    assert math.isclose(angles[0], 45.0)     # joint1 = -45 deg
    assert math.isclose(angles[1], 170.0)    # joint2 = +90 deg -> 180 clamped to 170


def test_missing_joint_keeps_current():
    out = trajectory_to_servo_points(['joint1'], [(1.0, [0.0])], [CAL1, CAL2], [90.0, 33.0])
    assert out[0][1] == [90.0, 33.0]


def test_bad_point_skipped():
    import pytest
    with pytest.raises(ValueError):
        trajectory_to_servo_points(['joint1', 'joint2'], [(1.0, [0.0])], [CAL1, CAL2], [90, 90])


def test_player_follows_timing():
    p = TrajectoryPlayer([90.0, 90.0])
    p.start(100.0, [(2.0, [110.0, 70.0])])
    assert p.sample(100.0) == [90.0, 90.0]
    mid = p.sample(101.0)
    assert math.isclose(mid[0], 100.0) and math.isclose(mid[1], 80.0)
    assert p.busy
    assert p.sample(102.5) == [110.0, 70.0]
    assert not p.busy


def test_player_multi_point_and_preempt():
    p = TrajectoryPlayer([90.0, 90.0])
    p.start(0.0, [(1.0, [100.0, 100.0]), (3.0, [120.0, 80.0])])
    assert math.isclose(p.sample(2.0)[0], 110.0)
    p.start(2.0, [(1.0, [90.0, 90.0])])          # new command pre-empts, starts from 110
    assert math.isclose(p.sample(2.5)[0], 100.0)


def test_zero_time_point_is_immediate_jump():
    p = TrajectoryPlayer([90.0, 90.0])
    p.start(5.0, [(0.0, [120.0, 60.0])])
    assert p.sample(5.0) == [120.0, 60.0]


def test_format_command():
    assert format_command([90.0, 45.4]) == b'90,45\n'
    assert format_command([float('nan'), 1.0]) is None


def test_invalid_times_and_calibration():
    import pytest
    for times in [(-1,), (1, 1), (2, 1), (float('nan'),)]:
        with pytest.raises(ValueError):
            trajectory_to_servo_points(['joint1','joint2'], [(t,[0,0]) for t in times], [CAL1,CAL2],[90,90])
    with pytest.raises(ValueError):
        ServoCal('joint1', sign=0)


def test_delayed_start_holds_until_start_time():
    p = TrajectoryPlayer([90.0, 90.0])
    p.start(10.0, [(1.0, [100.0, 80.0])])        # e.g. future header.stamp
    assert p.sample(9.5) == [90.0, 90.0]
    assert math.isclose(p.sample(10.5)[0], 95.0)


def test_joint_limit_ranges_map_onto_servo_travel():
    # URDF: joint1, joint2 +-80 deg (center 90); joint3, joint4 -20..+140 deg (center 30)
    cal3 = ServoCal('joint3', center=30.0)
    for cal, lo, hi in ((CAL1, -1.3963, 1.3963), (CAL2, -1.3963, 1.3963),
                        (cal3, -0.3491, 2.4435)):
        assert math.isclose(rad_to_servo_deg(lo, cal), 10.0, abs_tol=0.01)
        assert math.isclose(rad_to_servo_deg(hi, cal), 170.0, abs_tol=0.01)
    assert rad_to_servo_deg(0.0, cal3) == 30.0
