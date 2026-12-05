from types import SimpleNamespace
from geometry_msgs.msg import Pose, Vector3
from std_msgs.msg import Header
from builtin_interfaces.msg import Duration
class Marker:
    CUBE=1; SPHERE=2; TEXT_VIEW_FACING=9; ADD=0
    def __init__(self):
        self.header=Header(); self.pose=Pose(); self.scale=Vector3(); self.color=SimpleNamespace(r=0.,g=0.,b=0.,a=0.); self.lifetime=Duration()
class MarkerArray:
    def __init__(self): self.markers=[]
