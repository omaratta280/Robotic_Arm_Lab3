class _Point:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class _Pose:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.position = _Point(x, y, z)


class PickAndPlace:
    class Goal:
        def __init__(self, pick=(0, 0, 0), drop=(0, 0, 0)):
            self.pick_pose = _Pose(*pick)
            self.drop_pose = _Pose(*drop)

    class Result:
        def __init__(self):
            self.success = False

    class Feedback:
        def __init__(self):
            self.distance = 0
            self.status = 0
