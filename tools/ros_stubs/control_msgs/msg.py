from std_msgs.msg import Header
from trajectory_msgs.msg import JointTrajectoryPoint
class JointTrajectoryControllerState:
    def __init__(self):
        self.header=Header()
        self.joint_names=[]
        self.desired=JointTrajectoryPoint()
