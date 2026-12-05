import time
from enum import Enum


class ClockType(Enum):
    ROS_TIME = 1
    SYSTEM_TIME = 2
    STEADY_TIME = 3


class Clock:
    def __init__(self, clock_type=ClockType.SYSTEM_TIME):
        self.clock_type = clock_type

    def now(self):
        from rclpy.time import Time
        return Time(nanoseconds=time.time_ns())
