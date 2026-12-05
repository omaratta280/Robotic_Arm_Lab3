from _strict import Msg


class Point(Msg):
    __slots__ = ('x', 'y', 'z')
    _defaults = {'x': 0.0, 'y': 0.0, 'z': 0.0}


class Quaternion(Msg):
    __slots__ = ('x', 'y', 'z', 'w')
    _defaults = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}


class Pose(Msg):
    __slots__ = ('position', 'orientation')
    _defaults = {'position': Point, 'orientation': Quaternion}


class Vector3(Msg):
    __slots__ = ('x', 'y', 'z')
    _defaults = {'x': 0.0, 'y': 0.0, 'z': 0.0}


class PoseArray:
    def __init__(self): self.poses=[]
