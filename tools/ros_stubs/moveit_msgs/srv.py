from _strict import Msg
from moveit_msgs.msg import PlanningScene


class ApplyPlanningScene:
    class Request(Msg):
        __slots__ = ('scene',)
        _defaults = {'scene': PlanningScene}

    class Response(Msg):
        __slots__ = ('success',)
        _defaults = {'success': False}
