"""
Class controlling the motion planning, part of the MotionPlanningInterface
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from sensor_msgs.msg import JointState
from moveit_msgs.msg import JointConstraint, PlanningOptions, Constraints

# TODO: Don't forget gripper

class MotionPlanner():
    def __init__(self, node):
        self.node = node
 
        self.node.action_client = ActionClient(self.node, MoveGroup, 'move_action')
        self._client = self.node.action_client
        # self._client = self.node.ActionClient(self, MoveGroup, 'move_action') # TODO need to check this
        if not self._client.wait_for_server(timeout_sec=10):
            raise RuntimeError("move_action action server not ready")


        # not sure if this is the best way to do this
        self._subscriber = self.node.create_subscription(JointState, 'joint_states', self.subscriber_callback, 10)

        self.current_jointstates = JointState()
        self.num_joints = 7                     # TODO need to get  this dynamically
        self.joint_tol = 0.0001                 # TODO what to put here?
        self.joint_weight = 1.0                  # TODO what to put here?

    def subscriber_callback(self, msg):
        self.current_jointstates = msg # TODO may need to make these individual

    def plan_config_to_config_path(self, goal_config, start_config = None):
        #start config and goal_config on the JointState form
        goal_msg = MoveGroup.Goal()

        # Setting up the Working Parameters
        goal_msg.request.workspace_parameters.header.stamp = self.node.get_clock().now().to_msg()
        # goal_msg.request.workspace_parameters.header.stamp.nanosec = start_config.header.stamp.nanosec
        goal_msg.request.workspace_parameters.header.frame_id = 'base' #start_config.header.frame_id

        goal_msg.request.workspace_parameters.min_corner.x = -1.0
        goal_msg.request.workspace_parameters.min_corner.y = -1.0
        goal_msg.request.workspace_parameters.min_corner.z = -1.0

        goal_msg.request.workspace_parameters.max_corner.x = 1.0
        goal_msg.request.workspace_parameters.max_corner.y = 1.0
        goal_msg.request.workspace_parameters.max_corner.z = 1.0

        if start_config is not None:

            # Setting Up the start_state, expecting start_config in the joint state type
            goal_msg.request.start_state.joint_state.header.stamp.sec = start_config.header.stamp.sec
            goal_msg.request.start_state.joint_state.header.stamp.nanosec = start_config.header.stamp.nanosec
            goal_msg.request.start_state.joint_state.header.frame_id = start_config.header.frame_id

            goal_msg.request.start_state.joint_state.name = start_config.name
            goal_msg.request.start_state.joint_state.position = start_config.position

        else:
            # Setting Up the start_state, expecting start_config in the joint state type
            goal_msg.request.start_state.joint_state.header.stamp.sec = self.current_jointstates.header.stamp.sec
            goal_msg.request.start_state.joint_state.header.stamp.nanosec = self.current_jointstates.header.stamp.nanosec
            goal_msg.request.start_state.joint_state.header.frame_id = self.current_jointstates.header.frame_id

            goal_msg.request.start_state.joint_state.name = self.current_jointstates.name
            goal_msg.request.start_state.joint_state.position = self.current_jointstates.position

        constraints = Constraints()
        for i in range(self.num_joints):
            jc = JointConstraint()
            jc.joint_name = goal_config.name[i]
            jc.position = goal_config.position[i]
            jc.tolerance_above = self.joint_tol
            jc.tolerance_below = self.joint_tol
            jc.weight = self.joint_weight
            constraints.joint_constraints.append(jc)

        goal_msg.request.goal_constraints = [constraints]

        # goal_msg.request.planning_options = PlanningOptions()

        # Setting up the goal_contraints
        # weight = 1.0
        # goal_msg.request.goal_contraints.name = ""
        # goal_msg.request.joint_constraints = JointContraints[7]    #not sure how to format this array, man i hate arrays in ros
        # goal_msg.request.joint_constraints[0].joint_name = goal_config.name[0]
        # goal_msg.request.joint_constraints[0].position = goal_config.position[0]
        # goal_msg.request.joint_constraints[0].tolerance_above = tolerance
        # goal_msg.request.joint_constraints[0].tolerance_below = tolerance
        # goal_msg.request.joint_constraints[0].weight = weight

        # goal_msg.request.joint_constraints[1].joint_name = goal_config.position[1]
        # goal_msg.request.joint_constraints[1].position = goal_config.position[1]
        # goal_msg.request.joint_constraints[1].tolerance_above = tolerance
        # goal_msg.request.joint_constraints[1].tolerance_below = tolerance
        # goal_msg.request.joint_constraints[1].weight = weight

        # goal_msg.request.joint_constraints[2].joint_name = goal_config.position[2]
        # goal_msg.request.joint_constraints[2].position = goal_config.position[2]
        # goal_msg.request.joint_constraints[2].tolerance_above = tolerance
        # goal_msg.request.joint_constraints[2].tolerance_below = tolerance
        # goal_msg.request.joint_constraints[2].weight = weight

        # goal_msg.request.joint_constraints[3].joint_name = goal_config.position[3]
        # goal_msg.request.joint_constraints[3].position = goal_config.position[3]
        # goal_msg.request.joint_constraints[3].tolerance_above = tolerance
        # goal_msg.request.joint_constraints[3].tolerance_below = tolerance
        # goal_msg.request.joint_constraints[3].weight = weight

        # goal_msg.request.joint_constraints[4].joint_name = goal_config.position[4]
        # goal_msg.request.joint_constraints[4].position = goal_config.position[4]
        # goal_msg.request.joint_constraints[4].tolerance_above = tolerance
        # goal_msg.request.joint_constraints[4].tolerance_below = tolerance
        # goal_msg.request.joint_constraints[4].weight = weight

        # goal_msg.request.joint_constraints[5].joint_name = goal_config.position[5]
        # goal_msg.request.joint_constraints[5].position = goal_config.position[5]
        # goal_msg.request.joint_constraints[5].tolerance_above = tolerance
        # goal_msg.request.joint_constraints[5].tolerance_below = tolerance
        # goal_msg.request.joint_constraints[5].weight = weight

        # goal_msg.request.joint_constraints[6].joint_name = goal_config.position[6]
        # goal_msg.request.joint_constraints[6].position = goal_config.position[6]
        # goal_msg.request.joint_constraints[6].tolerance_above = tolerance
        # goal_msg.request.joint_constraints[6].tolerance_below = tolerance
        # goal_msg.request.joint_constraints[6].weight = weight

        # goal_msg.request.joint_constraints[7].joint_name = goal_config.position[7]
        # goal_msg.request.joint_constraints[7].position = goal_config.position[7]
        # goal_msg.request.joint_constraints[7].tolerance_above = tolerance
        # goal_msg.request.joint_constraints[7].tolerance_below = tolerance
        # goal_msg.request.joint_constraints[7].weight = weight
        
        # No need to set up the path constraints

        # No need to set up the trajectories constraints

        goal_msg.request.pipeline_id = 'ompl'

        goal_msg.request.group_name = 'fer_arm'

        goal_msg.request.num_planning_attempts = 10

        goal_msg.request.allowed_planning_time = 5.0

        goal_msg.request.max_velocity_scaling_factor=0.1
        goal_msg.request.max_acceleration_scaling_factor=0.1

        self._client.wait_for_server()

        self._future = self._client.send_goal_async(goal_msg)

        return self._future
            







            







        
