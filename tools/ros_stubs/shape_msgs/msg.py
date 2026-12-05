from _strict import Msg


class SolidPrimitive(Msg):
    BOX = 1
    SPHERE = 2
    CYLINDER = 3
    CONE = 4
    __slots__ = ('type', 'dimensions')
    _defaults = {'type': 0, 'dimensions': list}
