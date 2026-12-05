"""Pure-Python servo maths for the serial bridge (no ROS imports -> unit-testable).

Conversion:  servo_deg = center + sign * degrees(joint_rad) + offset,  then clamped to [lo, hi].
  center  : servo angle that corresponds to joint angle 0 (usually 90)
  sign    : +1 or -1 to flip the direction of rotation
  offset  : fine calibration in servo degrees
  lo, hi  : safe mechanical limits of that servo (the Arduino clamps again)
"""
import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple


@dataclass
class ServoCal:
    name: str                 # joint name in the JointTrajectory message
    center: float = 90.0
    sign: float = 1.0
    offset: float = 0.0
    lo: float = 10.0
    hi: float = 170.0

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (self.center, self.sign, self.offset, self.lo, self.hi)):
            raise ValueError('Non-finite calibration')
        if self.sign not in (-1.0, 1.0) or not 0 <= self.lo < self.hi <= 180:
            raise ValueError('Invalid servo calibration')
        if not self.lo <= self.center + self.offset <= self.hi:
            raise ValueError('Servo home outside calibrated range')

    def home(self) -> float:
        return clamp(self.center + self.offset, self.lo, self.hi)


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def rad_to_servo_deg(rad: float, cal: ServoCal) -> float:
    """Convert a joint angle in radians to a clamped servo angle in degrees."""
    if not math.isfinite(rad):
        raise ValueError(f'non-finite joint position: {rad}')
    return clamp(cal.center + cal.sign * math.degrees(rad) + cal.offset, cal.lo, cal.hi)


def trajectory_to_servo_points(
        joint_names: Sequence[str],
        points: Sequence[Tuple[float, Sequence[float]]],
        cals: Sequence[ServoCal],
        current: Sequence[float]) -> List[Tuple[float, List[float]]]:
    """Convert trajectory points to servo-space waypoints.

    joint_names : names from the JointTrajectory message
    points      : [(time_from_start_seconds, [positions in rad ...]), ...]
    cals        : calibration of each servo, in Arduino argument order (a1..a4)
    current     : current servo angles (used if a servo's joint is absent from the message)

    Returns [(t, [servo1_deg, ..., servo4_deg]), ...] in message order.
    Malformed points reject the whole trajectory.
    """
    if len(set(joint_names)) != len(joint_names):
        raise ValueError('Duplicate joint names')
    index = {name: i for i, name in enumerate(joint_names)}
    previous = -1.0
    out: List[Tuple[float, List[float]]] = []
    for t, positions in points:
        if len(positions) != len(joint_names) or not all(math.isfinite(v) for v in positions):
            raise ValueError('Invalid positions')
        if not math.isfinite(t) or t < 0 or t <= previous:
            raise ValueError('Invalid trajectory timing')
        previous = t
        angles = []
        for k, cal in enumerate(cals):
            i = index.get(cal.name)
            angles.append(float(current[k]) if i is None
                          else rad_to_servo_deg(positions[i], cal))
        out.append((max(0.0, float(t)), angles))
    out.sort(key=lambda p: p[0])
    return out


class TrajectoryPlayer:
    """Linear interpolation between waypoints so servo motion follows trajectory timing."""

    def __init__(self, initial: Sequence[float]):
        self.current: List[float] = [float(v) for v in initial]
        self._wps: List[Tuple[float, List[float]]] = []

    @property
    def busy(self) -> bool:
        return bool(self._wps)

    def start(self, now: float, points: Sequence[Tuple[float, Sequence[float]]]) -> None:
        """Begin a new trajectory at time `now` (a new one pre-empts the old one)."""
        if not points:
            return
        wps = [(now, list(self.current))]
        wps += [(now + t, list(a)) for t, a in points]
        self._wps = wps

    def stop(self):
        self._wps = []

    def sample(self, now: float) -> List[float]:
        wps = self._wps
        if not wps:
            return list(self.current)
        if now >= wps[-1][0]:
            self.current = list(wps[-1][1])
            self._wps = []
            return list(self.current)
        for i in range(len(wps) - 1):
            t0, a0 = wps[i]
            t1, a1 = wps[i + 1]
            if t0 <= now < t1:
                f = (now - t0) / (t1 - t0)
                self.current = [x0 + f * (x1 - x0) for x0, x1 in zip(a0, a1)]
                return list(self.current)
        return list(self.current)   # now is before the first waypoint (not expected)


def format_command(angles: Sequence[float]) -> Optional[bytes]:
    """'a1,a2,a3,a4\\n' with integer degrees, e.g. b'90,90,30,30\\n'."""
    if not all(math.isfinite(a) for a in angles):
        return None
    return (','.join(str(int(round(a))) for a in angles) + '\n').encode('ascii')
