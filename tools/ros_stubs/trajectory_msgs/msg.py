from builtin_interfaces.msg import Duration
from std_msgs.msg import Header


class JointTrajectoryPoint:
    def __init__(self):
        self.positions = []
        self.velocities = []
        self.accelerations = []
        self.effort = []
        self.time_from_start = Duration()


class JointTrajectory:
    def __init__(self):
        self.header = Header()
        self.joint_names = []
        self.points = []
