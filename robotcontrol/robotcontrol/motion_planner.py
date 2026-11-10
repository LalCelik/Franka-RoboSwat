"""
Class controlling the motion planning, part of the MotionPlanningInterface

ACTION CLIENTS:
  + move_action (MoveGroup): Action client for planning robot motion.
  + execute_trajectory (ExecuteTrajectory): Action client for executing planned trajectories.
"""

from geometry_msgs.msg import Point, PoseStamped, Quaternion, Pose
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
import rclpy.parameter
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from sensor_msgs.msg import JointState
from moveit_msgs.msg import JointConstraint, Constraints, RobotState
from moveit_msgs.srv import GetPositionIK, GetPositionFK, GetCartesianPath
from moveit_msgs.msg import PositionIKRequest
from .robot_state import RobotState

# TODO: Don't forget gripper
# Gripper open: 0.035 | 0.035 for both fingers
# Gripper close: 0.0 | 0.0 for both fingers

# TODO: Should we execute right away? Or just plan and save trajectory?

# TODO: Use IK and FK from RobotState class instead of directly from the clients

# TODO: Error hanlding  for action clients and service calls

# TODO: In cartesian path planning
    #if at start position: plan one path
    #if not at start position: plan path to start position, then plan path to goal position

# TODO: Where to put the named configurations? Should we put in yaml or hard code or something else?

# TODO: Lal and danish ran into same issue where the robot plans but can't execute because start_pose is too far from current pose

# Questions for Matt:
    # 1. Should we always plan to the start position before planning a cartesian path? No, don't need to...
    # 2. What is the recommended way to handle named configurations? SRDF, YAML or hard code? Use name field in Constraint
    # 3. How to handle gripper states within the motion planning interface? Motion planner should handle gripper
    # 4. How to set max cartesian step size and speed? These don't realy matter...

class MotionPlanner():
    """
    Class for controlling the motion planning of the robot.

    Attributes:
        node (rclpy.node.Node): The ROS2 node used for communication with action servers and service clients.
    """

    def __init__(self, node, robot_state):
        self.node = node
        # self.declare_parameters()
        self.robot_state = robot_state

        self.node.declare_parameter('robot_description_semantic', "" )
        self.srdf_params = self.node.get_parameter('robot_description_semantic').value

        # self.ready = self.node.get_parameter('ready.positions').value
        # self.extended = self.node.get_parameter('extended.positions').value
        # self.open = self.node.get_parameter('open.positions').value
        # self.close = self.node.get_parameter('close.positions').value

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
        self.open = {
            "joint1_val": 0.035,
            "joint2_val": 0.035 
        }
        self.close = {
            "joint1_val": 0.0,
            "joint2_val": 0.0
        }
    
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

        # Avg traj time = 3 sec -> control freq = 1000 Hz -> 1 tick / ms -> 2m bound box / 3000 total ticks = 0.66e-3 m/tick
        self.cart_max_step_size = 0.66e-3
        self.max_cartesian_speed = 1e-2  # TODO: What to put here? Matt said it doesn't matter...

    def subscriber_callback(self, msg):
        self.current_jointstates = msg # TODO Use RobotState for this

    # def declare_parameters(self):
    #     for config in ['ready', 'extended', 'open', 'close']:
    #         self.node.declare_parametes(config,[
    #             ("group_name", ''),
    #             ("names", ['']),
    #             ("positions", ['0.0'])
    #         ]) 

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

    async def plan_config_to_config_path(self, goal_config, start_config = None, name_config = None):
        """
        Plan and execute a path from any starting joint config to any goal joint config

        Args:
            goal_config (JointState): The target joint configuration as a JointState message.
            start_config (JointState, optional): The starting joint configuration as a JointState message. If None, uses the current joint states.
        Returns:
            The planned path as a response from the MoveGroup action server.
        """
        #start config and goal_config on the JointState form
        goal_msg = MoveGroup.Goal()

        # Setting up the Working Parameters
        goal_msg.request.workspace_parameters.header.stamp = self.node.get_clock().now().to_msg()
        goal_msg.request.workspace_parameters.header.frame_id = 'base'
        goal_msg.planning_options.plan_only = True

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

        if(name_config != "open" and name_config != "close"):
            for i in range(self.num_joints):
                jc = JointConstraint()
                jc.joint_name = goal_config.name[i]
                jc.position = goal_config.position[i]
                jc.tolerance_above = self.joint_tol
                jc.tolerance_below = self.joint_tol
                jc.weight = self.joint_weight
                constraints.joint_constraints.append(jc)
        else:
            for i in range(2):
                jc = JointConstraint()
                jc.joint_name = goal_config.name[i]
                jc.position = goal_config.position[i]
                jc.tolerance_above = self.joint_tol
                jc.tolerance_below = self.joint_tol
                jc.weight = self.joint_weight
                constraints.joint_constraints.append(jc)

        goal_msg.request.goal_constraints = [constraints]

        goal_msg.request.pipeline_id = 'ompl'

        if name_config == "ready" or name_config == "extended" or name_config == None:
            goal_msg.request.group_name = 'fer_arm'
        elif name_config == "open" or name_config == "close":
            goal_msg.request.group_name = 'hand'

        goal_msg.request.num_planning_attempts = 10
        goal_msg.request.allowed_planning_time = 5.0
        goal_msg.request.max_velocity_scaling_factor=0.1
        goal_msg.request.max_acceleration_scaling_factor=0.1

        self.node.moveGroup_action_client.wait_for_server()

        self._future = await self.node.moveGroup_action_client.send_goal_async(goal_msg)
        result = (await self._future.get_result_async()).result

        return result.planned_trajectory
            
    async def plan_to_pose_path(self, position=None, orientation=None, start_config=None):
        """
        Plan a path to any Cartisian pose.

        Args:
            position (Point, optional): Goal end effector position
            orientation (Quaternion, optional): Goal end effector orientation
            start_config (JointState, optional): JointState object of starting configuration. Uses current if not specified.
        Returns:
            The planned path as a response from the MoveGroup action server.
        """
        stamp = self.node.get_clock().now().to_msg()
        goal_position = Point()
        goal_orientation = Quaternion()
        _, _, _, _, start_joint_positions = self.get_start_config(start_config)
        if position is None and orientation is None:
            raise RuntimeError('Path planning was requested without a position or orientation, must specify at least one!')
        elif position is None:
            js = JointState()
            js.position = start_joint_positions
            response = await self.robot_state.getFK(js, self.node.link_names)
            
            goal_position.x = response[-1].pose.position.x
            goal_position.y = response[-1].pose.position.y
            goal_position.z = response[-1].pose.position.z
            
            goal_orientation = orientation
        elif orientation is None:
            # TODO: Merge conflict - use FK to get current orientation :(
            # If not given orientation command move to goal position
            goal_position = position

            fk_request = GetPositionFK.Request()
            fk_request.header.stamp = stamp
            fk_request.fk_link_names = self.node.link_names
            fk_request.robot_state.joint_state.header.stamp = stamp
            fk_request.robot_state.joint_state.name = self.node.joint_names
            fk_request.robot_state.joint_state.position = start_joint_positions
            response = await self.fk_client.call_async(fk_request)
            goal_orientation.x = response.pose_stamped[-1].pose.orientation.x
            goal_orientation.y = response.pose_stamped[-1].pose.orientation.y
            goal_orientation.z = response.pose_stamped[-1].pose.orientation.z
            goal_orientation.w = response.pose_stamped[-1].pose.orientation.w
        else:
            goal_position = position
            goal_orientation = orientation

        goal_pose = Pose()
        goal_pose.position = goal_position
        goal_pose.orientation = goal_orientation
        goal_config = await self.robot_state.getIK(goal_pose, 'fer_arm', self.node.link_names)

        # Use plan_config_to_config_path
        self.node.get_logger().info(f"Goal config {goal_config}")
        self.node.get_logger().info(f"Start config {start_config}")

        planned_trajectory = await self.plan_config_to_config_path(goal_config, start_config=start_config)
        return planned_trajectory

    async def plan_cartesian_path(self, start_pose, goal_pose):
        """
        Plan a Cartesian path from start_pose to goal_pose

        Args:
            start_pose (Pose): The starting pose of the end-effector
            goal_pose (Pose): The desired goal pose of the end-effector
        Returns:
            The planned Cartesian path as a response from the Cartesian path service.
        """
        
        # Use IK to get the start state for the Cartesian path
        # TODO: Replace this with RobotState
        stamp = self.node.get_clock().now().to_msg()
        start_request = GetPositionIK.Request()
        start_msg = start_request.ik_request
        start_msg.group_name = 'fer_arm'

        # Seed IK with starting config
        # seed = JointState()
        # seed.header.stamp = stamp
        # seed.name = self.node.joint_names
        # # seed.position = start_joint_positions     # TODO what to use for Cartesian path start state
        # seed_state = RobotState()
        # seed_state.joint_state = seed
        # start_msg.robot_state = seed_state
        
        # start_msg.ik_link_name = 'fer_link8'

        start_msg.pose_stamped.header.stamp = stamp
        start_msg.pose_stamped.pose.position = start_pose.position
        start_msg.pose_stamped.pose.orientation = start_pose.orientation

        future_response = await self.ik_client.call_async(start_request)
        start_config = future_response.solution.joint_state

        # Use the Cartesian path service to plan the path
        request = GetCartesianPath.Request()
        request.header.frame_id = 'base'
        request.group_name = 'fer_arm'
        request.start_state.joint_state = start_config
        request.waypoints = [goal_pose]
        request.max_step = self.cart_max_step_size
        request.max_cartesian_speed = self.max_cartesian_speed
        future_response = await self.cart_client.call_async(request)
        return future_response.solution

    async def plan_path_config(self, start_pose, named_config):
    
        # start_ik_request = GetPositionIK.Request()
        # start_msg = start_ik_request.ik_request

        # seed = JointState()

        

        # # Seed IK with starting config
        # stamp = self.node.get_clock().now().to_msg()
        # seed.header.stamp = stamp
        # # seed.position = start_joint_positions
        # seed_state = RobotState()
        # seed_state.joint_state = seed
        # start_msg.robot_state = seed_state
        
        # # goal_msg.ik_link_name = 'fer_link8'

        # start_msg.pose_stamped.header.stamp = stamp
        # start_msg.pose_stamped.pose.position = start_pose.position
        # start_msg.pose_stamped.pose.orientation = start_pose.orientation
        
        if(named_config == "ready" or named_config == "extended"):
            future_response = await self.robot_state.getIK(start_pose, 'fer_arm', None)
            # start_msg.group_name = 'fer_arm'
            # seed.name = self.node.joint_names
        else:
            future_response = await self.robot_state.getIK(start_pose, 'hand', None)
            # start_msg.group_name = 'hand'
            # seed.name = ["fer_finger_joint1", "fer_finger_joint2"]

        # future_response = await self.ik_client.call_async(start_ik_request)
        start_config = future_response.solution.joint_state

        goal_config = JointState()

        if(named_config == 'ready'):
            goal_config = JointState()
            goal_config.header.stamp = stamp
            goal_config.header.frame_id = 'base'
            goal_config.name = self.node.joint_names
            goal_config.position = [self.ready["joint1_val"], 
                                     self.ready["joint2_val"],
                                     self.ready["joint3_val"],
                                     self.ready["joint4_val"],
                                     self.ready["joint5_val"],
                                     self.ready["joint6_val"],
                                     self.ready["joint7_val"]]
        elif(named_config == 'extended'):
            goal_config.header.stamp = stamp
            goal_config.header.frame_id = 'base'
            goal_config.name = self.node.joint_names
            goal_config.position = [self.extended["joint1_val"], 
                                     self.extended["joint2_val"],
                                     self.extended["joint3_val"],
                                     self.extended["joint4_val"],
                                     self.extended["joint5_val"],
                                     self.extended["joint6_val"],
                                     self.extended["joint7_val"]]
        elif(named_config == 'open'):
            goal_config.header.stamp = stamp
            goal_config.header.frame_id = 'base'
            goal_config.name = ['fer_finger_joint1', 'fer_finger_joint2']
            goal_config.position = [self.open["joint1_val"], 
                                     self.open["joint2_val"]]
        elif(named_config == 'close'):
            goal_config.header.stamp = stamp
            goal_config.header.frame_id = 'base'
            goal_config.name = ['fer_finger_joint1', 'fer_finger_joint2']
            goal_config.position = [self.close["joint1_val"], 
                                     self.close["joint2_val"]]

        await self.plan_config_to_config_path(goal_config, start_config, named_config)
        
    async def execute_trajectory(self, trajectory):
        """
        Execute a given trajectory using the robot's action client.

        Args:
            trajectory (RobotTrajectory): The trajectory to be executed.
        Returns:
            The future response from the action client.
        """
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = trajectory
        future = await self.node.executeTrajectory_action_client.send_goal_async(goal)
        return future