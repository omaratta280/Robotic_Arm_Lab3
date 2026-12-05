from _strict import Msg
from moveit_msgs.msg import (MotionPlanRequest, MoveItErrorCodes, PlanningOptions,
                             RobotState, RobotTrajectory)


class MoveGroup:
    class Goal(Msg):
        __slots__ = ('request', 'planning_options')
        _defaults = {'request': MotionPlanRequest, 'planning_options': PlanningOptions}

    class Result(Msg):
        __slots__ = ('error_code', 'trajectory_start', 'planned_trajectory',
                     'executed_trajectory', 'planning_time')
        _defaults = {'error_code': MoveItErrorCodes, 'trajectory_start': RobotState,
                     'planned_trajectory': RobotTrajectory,
                     'executed_trajectory': RobotTrajectory, 'planning_time': 0.0}

    class Feedback(Msg):
        __slots__ = ('state',)
        _defaults = {'state': ''}
