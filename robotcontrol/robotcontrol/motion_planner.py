"""
Class controlling the motion planning, part of the MotionPlanningInterface
"""

from geometry_msgs.msg import Point, PoseStamped, Quaternion
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
import rclpy.parameter
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from sensor_msgs.msg import JointState
from moveit_msgs.msg import JointConstraint, PlanningOptions, Constraints, RobotState
from moveit_msgs.srv import GetPositionIK, GetPositionFK, GetCartesianPath
from moveit_msgs.msg import PositionIKRequest
import xml.etree.ElementTree as ET

# TODO: Don't forget gripper
# Gripper open: 0.035 | 0.035 for both fingers
# Gripper close: 0.0 | 0.0 for both fingers

# TODO: Should we execute right away? Or just plan and save trajectory?

# TODO: Use IK and FK from RobotState class instead of directly from the clients

# TODO: Error hanlding  for action clients and service calls

class MotionPlanner():
    def __init__(self, node):
        self.node = node

        self.node.declare_parameter('robot_description_semantic', "" )
        self.srdf_params = self.node.get_parameter('robot_description_semantic').value

        self.ready = {
            "joint1_val": 0.0,
            "joint2_val": -0.7853981633974483,
            "joint3_val": 0.0,
            "joint4_val": -2.356194490192345,
            "joint5_val": 0.0,
            "joint6_val": 1.5707963267948966,
            "joint7_val": 0.7853981633974483
        }

        self.extended = {
            "joint1_val": 0.0,
            "joint2_val": 0.0,
            "joint3_val": 0.0,
            "joint4_val": -0.1,
            "joint5_val": 0.0,
            "joint6_val": 1.5707963267948966,
            "joint7_val": 0.7853981633974483
        }

        # self.node.declare_parameter('ready', "")
        # self.ready_config = self.node.get_parameter('ready').value
        # self.node.declare_parameter('extended', "")
        # self.extended_config = self.node.get_parameter('extended').value
        # self.node.declare_parameter('open', "")
        # self.extended_config = self.node.get_parameter('open').value
        # self.node.declare_parameter('close', "")
        # self.extended_config = self.node.get_parameter('close').value
 
        self.node.moveGroup_action_client = ActionClient(self.node, MoveGroup, 'move_action')
        self.node.executeTrajectory_action_client = ActionClient(self.node, ExecuteTrajectory, '/execute_trajectory')
        if not self.node.moveGroup_action_client.wait_for_server(timeout_sec=10):
            raise RuntimeError("move_action action server not ready")
        if not self.node.executeTrajectory_action_client.wait_for_server(timeout_sec=10):
            raise RuntimeError("execute_trajectory action server not ready")

        # TODO: Get IK and FK from RobotState class instead?
        self.cb_group = MutuallyExclusiveCallbackGroup()
        self.ik_client = self.node.create_client(GetPositionIK, 'compute_ik', callback_group=self.cb_group)
        self.fk_client = self.node.create_client(GetPositionFK, 'compute_fk', callback_group=self.cb_group)
        self.cart_client = self.node.create_client(GetCartesianPath, 'compute_cartesian_path', callback_group=self.cb_group)


        # TODO not sure if this is the best way to do this
        self._subscriber = self.node.create_subscription(JointState, 'joint_states', self.subscriber_callback, 10)

        self.current_jointstates = JointState()
        self.num_joints = 7                     # TODO need to get  this dynamically?
        self.joint_tol = 0.0001                 # TODO what to put here?
        self.joint_weight = 1.0                 # TODO what to put here?

    def subscriber_callback(self, msg):
        self.current_jointstates = msg # TODO may need to make these individual

    def get_start_config(self, start_config):
        """Unload the starting configuration, or use current joint states if not given"""
        if start_config is not None:
            stamp_sec = start_config.header.stamp.sec
            stamp_nanosec = start_config.header.stamp.nanosec
            frame_id = start_config.header.frame_id
            name = start_config.name
            position = start_config.position
        else:
            stamp_sec = self.current_jointstates.header.stamp.sec
            stamp_nanosec = self.current_jointstates.header.stamp.nanosec
            frame_id = self.current_jointstates.header.frame_id
            name = self.current_jointstates.name
            position = self.current_jointstates.position

        return stamp_sec, stamp_nanosec, frame_id, name, position

    def plan_config_to_config_path(self, goal_config, start_config = None):
        """Plan and execute a path from any starting joint config to any goal joint config"""
        #start config and goal_config on the JointState form
        goal_msg = MoveGroup.Goal()

        # Setting up the Working Parameters
        goal_msg.request.workspace_parameters.header.stamp = self.node.get_clock().now().to_msg()
        goal_msg.request.workspace_parameters.header.frame_id = 'base'

        goal_msg.request.workspace_parameters.min_corner.x = -1.0
        goal_msg.request.workspace_parameters.min_corner.y = -1.0
        goal_msg.request.workspace_parameters.min_corner.z = -1.0

        goal_msg.request.workspace_parameters.max_corner.x = 1.0
        goal_msg.request.workspace_parameters.max_corner.y = 1.0
        goal_msg.request.workspace_parameters.max_corner.z = 1.0

        stamp_sec, stamp_nanosec, frame_id, name, position = self.get_start_config(start_config)
        goal_msg.request.start_state.joint_state.header.stamp.sec = stamp_sec
        goal_msg.request.start_state.joint_state.header.stamp.nanosec = stamp_nanosec
        goal_msg.request.start_state.joint_state.header.frame_id = frame_id

        goal_msg.request.start_state.joint_state.name = name
        goal_msg.request.start_state.joint_state.position = position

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

        goal_msg.request.pipeline_id = 'ompl'

        goal_msg.request.group_name = 'fer_arm'

        goal_msg.request.num_planning_attempts = 10

        goal_msg.request.allowed_planning_time = 5.0

        goal_msg.request.max_velocity_scaling_factor=0.1
        goal_msg.request.max_acceleration_scaling_factor=0.1

        self.node.moveGroup_action_client.wait_for_server()

        self._future = self.node.moveGroup_action_client.send_goal_async(goal_msg)

        return self._future
            
    async def plan_to_pose_path(self, position=None, orientation=None, start_config=None):
        """
        Plan a path to any Cartisian pose.

        Args:
            position (Point) (optional): Goal end effector position
            orientation (Quaternion) (optional): Goal end effector orientation
            start_config (JointState) (optional): JointState object of starting configuration. Uses current if not specified.
        """
        stamp = self.node.get_clock().now().to_msg()
        goal_position = Point()
        goal_orientation = Quaternion()
        _, _, _, _, start_joint_positions = self.get_start_config(start_config)
        if position is None and orientation is None:
            raise RuntimeError('Path planning was requested without a position or orientation, must specify at least one!')
        elif position is None:
            # If not given a position command, stay in the current position and change orientation
            # TODO FK 
            fk_request = GetPositionFK.Request()
            fk_request.header.stamp = stamp
            fk_request.fk_link_names = self.node.link_names
            fk_request.robot_state.joint_state.header.stamp = stamp
            fk_request.robot_state.joint_state.name = self.node.joint_names
            fk_request.robot_state.joint_state.position = start_joint_positions
            response = await self.fk_client.call_async(fk_request)
            goal_position.x = response.pose_stamped[-1].pose.position.x
            goal_position.y = response.pose_stamped[-1].pose.position.y
            goal_position.z = response.pose_stamped[-1].pose.position.z
            
            goal_orientation = orientation
        elif orientation is None:
            # If not given orientation command move to goal position
            goal_position = position
            goal_orientation = Quaternion()
            goal_orientation.x = 0.0
            goal_orientation.y = 0.0
            goal_orientation.z = 0.0
            goal_orientation.w = 1.0
        else:
            goal_position = position
            goal_orientation = orientation

        # Use IK to get config of goal_pose
        goal_request = GetPositionIK.Request()
        goal_msg = goal_request.ik_request
        goal_msg.group_name = 'fer_arm'

        # Seed IK with starting config
        seed = JointState()
        seed.header.stamp = stamp
        seed.name = self.node.joint_names
        seed.position = start_joint_positions
        seed_state = RobotState()
        seed_state.joint_state = seed
        goal_msg.robot_state = seed_state
        
        # goal_msg.ik_link_name = 'fer_link8'

        goal_msg.pose_stamped.header.stamp = stamp
        goal_msg.pose_stamped.pose.position = goal_position
        goal_msg.pose_stamped.pose.orientation = goal_orientation

        future_response = await self.ik_client.call_async(goal_request)
        goal_config = future_response.solution.joint_state
        self.node.get_logger().info(f'Goal config:\n{goal_config}')
        self.node.get_logger().info(f'IK error:\n{future_response.error_code}')

        # goal_config = ik_response.solution.joint_state

        # Use plan_config_to_config_path
        self.plan_config_to_config_path(goal_config, start_config=start_config)

    async def plan_cartesian_path(self, start_pose, goal_pose):
        """
        Plan a Cartesian path from start_pose to goal_pose

        Args:
            start_pose (Pose): The starting pose of the end-effector
            goal_pose (Pose): The desired goal pose of the end-effector
        """
        pass
        # Use IK to get the start state for the Cartesian path
        # TODO: Replace this with RobotState
        stamp = self.node.get_clock().now().to_msg()
        start_request = GetPositionIK.Request()
        start_msg = start_request.ik_request
        start_msg.group_name = 'fer_arm'

        # Seed IK with starting config
        seed = JointState()
        seed.header.stamp = stamp
        seed.name = self.node.joint_names
        # seed.position = start_joint_positions     # TODO what to use for Cartesian path start state
        seed_state = RobotState()
        seed_state.joint_state = seed
        start_msg.robot_state = seed_state
        
        # start_msg.ik_link_name = 'fer_link8'

        start_msg.pose_stamped.header.stamp = stamp
        start_msg.pose_stamped.pose.position = start_pose.position
        start_msg.pose_stamped.pose.orientation = start_pose.orientation

        future_response = await self.ik_client.call_async(start_request)
        start_config = future_response.solution.joint_state

        # Use the Cartesian path service to plan the path
        request = GetCartesianPath.Request()
        request.header.frame_id = 'base'
        request.start_state = start_config
        request.waypoints = [goal_pose]
        future_response = await self.cart_client.call_async(request)

        self.execute_trajectory(future_response.solution)

    async def plan_path_config(self, start_pose, named_config):
        # self.srdf_params
        # xml = ET.fromstring(self.srdf_params)
        # for val in xml:
        #     self.node.get_logger().info(f'{val.tag} {val.attrib}')
        # self.node.get_logger().info(f'{xml[0].text}')
        
        #extended_config or ready_config

        # TODO change the 
        
        start_ik_request = GetPositionIK.Request()
        start_msg = start_ik_request.ik_request

        seed = JointState()

        if(named_config == "ready" or named_config == "extende"):
            start_msg.group_name = 'fer_arm'
            seed.name = self.node.joint_names
        else:
            start_msg.group_name = 'hand'
            seed.name = ["fer_finger_joint1", "fer_finger_joint2"]

        # Seed IK with starting config
        stamp = self.node.get_clock().now().to_msg()
        seed.header.stamp = stamp
        # seed.position = start_joint_positions
        seed_state = RobotState()
        seed_state.joint_state = seed
        start_msg.robot_state = seed_state
        
        # goal_msg.ik_link_name = 'fer_link8'

        start_msg.pose_stamped.header.stamp = stamp
        start_msg.pose_stamped.pose.position = start_pose.position
        start_msg.pose_stamped.pose.orientation = start_pose.orientation

        future_response = await self.ik_client.call_async(start_ik_request)
        start_config = future_response.solution.joint_state

        if(named_config == 'ready'):
            ready_config = JointState()
            ready_config.header.stamp = stamp
            ready_config.header.frame_id = 'base'
            ready_config.name = self.node.joint_names
            ready_config.position = [self.ready["joint1_val"], 
                                     self.ready["joint2_val"],
                                     self.ready["joint3_val"],
                                     self.ready["joint4_val"],
                                     self.ready["joint5_val"],
                                     self.ready["joint6_val"],
                                     self.ready["joint7_val"]]
            await self.plan_config_to_config_path(ready_config, start_config)
        elif(named_config == 'extended'):
            extended_config = JointState()
            extended_config.header.stamp = stamp
            extended_config.header.frame_id = 'base'
            extended_config.name = self.node.joint_names
            extended_config.position = [self.extended["joint1_val"], 
                                     self.extended["joint2_val"],
                                     self.extended["joint3_val"],
                                     self.extended["joint4_val"],
                                     self.extended["joint5_val"],
                                     self.extended["joint6_val"],
                                     self.extended["joint7_val"]]
            await self.plan_config_to_config_path(extended_config, start_config)
        # elif(named_config == 'open'):
        #     self.plan_config_to_config_path(self.open_config, start_config)
        # elif(named_config == 'open'):
        #     self.plan_config_to_config_path(self.close_config, start_config)

    # def get_start_config_from_pose(self, start_pose):
    #     # Seed IK with starting config
    #     seed = JointState()
    #     stamp = start_pose.header.stamp
    #     seed.header.stamp = stamp
    #     seed.name = self.node.joint_names
    #     # seed.position = start_joint_positions
    #     seed_state = RobotState()
    #     seed_state.joint_state = seed
    #     start_msg.robot_state = seed_state
        
    #     # goal_msg.ik_link_name = 'fer_link8'

    #     start_msg.pose_stamped.header.stamp = stamp
    #     start_msg.pose_stamped.pose.position = start_pose.pose.position
    #     start_msg.pose_stamped.pose.orientation = start_pose.pose.orientation

    #     future_response = await self.ik_client.call_async(start_ik_request)
    #     start_config = future_response.solution.joint_state
        
        
    async def execute_trajectory(self, trajectory):
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = trajectory
        future = self.node.executeTrajectory_action_client.send_goal_async(goal)
        return future
        




            


