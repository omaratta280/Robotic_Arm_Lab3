"""Field names as in moveit_msgs (ROS 2 Humble)."""
from _strict import Msg
from geometry_msgs.msg import Pose, Vector3
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from trajectory_msgs.msg import JointTrajectory


class JointConstraint(Msg):
    __slots__ = ('joint_name', 'position', 'tolerance_above', 'tolerance_below', 'weight')
    _defaults = {'joint_name': '', 'position': 0.0, 'tolerance_above': 0.0,
                 'tolerance_below': 0.0, 'weight': 0.0}


class Constraints(Msg):
    __slots__ = ('name', 'joint_constraints', 'position_constraints',
                 'orientation_constraints', 'visibility_constraints')
    _defaults = {'name': '', 'joint_constraints': list, 'position_constraints': list,
                 'orientation_constraints': list, 'visibility_constraints': list}


class RobotState(Msg):
    __slots__ = ('joint_state', 'multi_dof_joint_state', 'attached_collision_objects', 'is_diff')
    _defaults = {'joint_state': JointState, 'multi_dof_joint_state': None,
                 'attached_collision_objects': list, 'is_diff': False}


class WorkspaceParameters(Msg):
    __slots__ = ('header', 'min_corner', 'max_corner')
    _defaults = {'header': Header, 'min_corner': Vector3, 'max_corner': Vector3}


class MotionPlanRequest(Msg):
    __slots__ = ('workspace_parameters', 'start_state', 'goal_constraints', 'path_constraints',
                 'trajectory_constraints', 'reference_trajectories', 'pipeline_id',
                 'planner_id', 'group_name', 'num_planning_attempts', 'allowed_planning_time',
                 'max_velocity_scaling_factor', 'max_acceleration_scaling_factor',
                 'cartesian_speed_end_effector_link', 'max_cartesian_speed')
    _defaults = {'workspace_parameters': WorkspaceParameters, 'start_state': RobotState,
                 'goal_constraints': list, 'path_constraints': Constraints,
                 'trajectory_constraints': None, 'reference_trajectories': list,
                 'pipeline_id': '', 'planner_id': '', 'group_name': '',
                 'num_planning_attempts': 0, 'allowed_planning_time': 0.0,
                 'max_velocity_scaling_factor': 0.0, 'max_acceleration_scaling_factor': 0.0,
                 'cartesian_speed_end_effector_link': '', 'max_cartesian_speed': 0.0}


class CollisionObject(Msg):
    ADD = 0
    REMOVE = 1
    APPEND = 2
    MOVE = 3
    __slots__ = ('header', 'pose', 'id', 'type', 'primitives', 'primitive_poses', 'meshes',
                 'mesh_poses', 'planes', 'plane_poses', 'subframe_names', 'subframe_poses',
                 'operation')
    _defaults = {'header': Header, 'pose': Pose, 'id': '', 'type': None, 'primitives': list,
                 'primitive_poses': list, 'meshes': list, 'mesh_poses': list, 'planes': list,
                 'plane_poses': list, 'subframe_names': list, 'subframe_poses': list,
                 'operation': 0}


class PlanningSceneWorld(Msg):
    __slots__ = ('collision_objects', 'octomap')
    _defaults = {'collision_objects': list, 'octomap': None}


class PlanningScene(Msg):
    __slots__ = ('name', 'robot_state', 'robot_model_name', 'fixed_frame_transforms',
                 'allowed_collision_matrix', 'link_padding', 'link_scale', 'object_colors',
                 'world', 'is_diff')
    _defaults = {'name': '', 'robot_state': RobotState, 'robot_model_name': '',
                 'fixed_frame_transforms': list, 'allowed_collision_matrix': None,
                 'link_padding': list, 'link_scale': list, 'object_colors': list,
                 'world': PlanningSceneWorld, 'is_diff': False}


class PlanningOptions(Msg):
    __slots__ = ('planning_scene_diff', 'plan_only', 'look_around', 'look_around_attempts',
                 'max_safe_execution_cost', 'replan', 'replan_attempts', 'replan_delay')
    _defaults = {'planning_scene_diff': PlanningScene, 'plan_only': False, 'look_around': False,
                 'look_around_attempts': 0, 'max_safe_execution_cost': 0.0, 'replan': False,
                 'replan_attempts': 0, 'replan_delay': 0.0}


class MoveItErrorCodes(Msg):
    SUCCESS = 1
    FAILURE = 99999
    PLANNING_FAILED = -1
    __slots__ = ('val', 'message', 'source')
    _defaults = {'val': 0, 'message': '', 'source': ''}


class RobotTrajectory(Msg):
    __slots__ = ('joint_trajectory', 'multi_dof_joint_trajectory')
    _defaults = {'joint_trajectory': JointTrajectory, 'multi_dof_joint_trajectory': None}
