from enum import Enum


class GoalResponse(Enum):
    REJECT = 1
    ACCEPT = 2


class CancelResponse(Enum):
    REJECT = 1
    ACCEPT = 2


class ActionServer:
    def __init__(self, node, action_type, name, execute_callback=None, goal_callback=None,
                 cancel_callback=None, callback_group=None):
        self.name = name
        self.execute_callback = execute_callback
        self.goal_callback = goal_callback
        self.cancel_callback = cancel_callback


class ActionClient:
    """Stand-in: the test installs `backend` (an object with send_goal(goal) -> future)."""
    backend = None

    def __init__(self, node, action_type, name, callback_group=None):
        self.name = name
        ActionClient.last = self

    def server_is_ready(self):
        return ActionClient.backend is not None and ActionClient.backend.ready

    def send_goal_async(self, goal):
        return ActionClient.backend.send_goal(goal)
