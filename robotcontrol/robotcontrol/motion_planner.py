"""
Class controlling the motion planning, part of the MotionPlanningInterface.

ACTION CLIENTS:
  + move_action (MoveGroup): Action client for planning robot motion.
  + /execute_trajectory (ExecuteTrajectory): Action client for executing planned trajectories.
  + /fer_gripper/grasp (Grasp): Action client for controlling the gripper.

CLIENTS:
  + cart_client (GetCartesianPath): Service client for computing Cartesian paths.
  + ik_client (GetPositionIK): Service client for computing inverse kinematics.

Parameters:
  + ready, extended, open, close (.positions double array): Joint positions of the named
    configurations.
  + arm_joints.names, hand_joints.names (string array): Joint names of the arm and gripper.
  + extended.group_name, open.group_name (string): Planning groups of the arm and gripper.
  + robot_description_semantic (string): SRDF of the robot.

"""

from franka_msgs.action import Grasp
from geometry_msgs.msg import Point
from geometry_msgs.msg import Pose
from geometry_msgs.msg import Quaternion
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints
from moveit_msgs.msg import JointConstraint
from moveit_msgs.msg import RobotTrajectory
from moveit_msgs.srv import GetCartesianPath
from moveit_msgs.srv import GetPositionIK
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from sensor_msgs.msg import JointState


class MotionPlanner:
    """Class for controlling the motion planning of the robot."""

    def __init__(self, node, robot_state):
        """
        Create the action and service clients and read the named configurations.

        Args:
            node (Node): The ROS2 node used for communication with action servers and
                service clients.
            robot_state (RobotState): Provides kinematics and the current joint state.

        """
        self.node = node
        self.robot_state = robot_state
        self.node.declare_parameter('robot_description_semantic', '')
        self.node.declare_parameter('vel_scaling', 0.25)
        self.node.declare_parameter('acc_scaling', 0.25)
        self.srdf_params = self.node.get_parameter('robot_description_semantic').value

        self.ready = self.node.get_parameter('ready.positions').value
        self.ready_swat = self.node.get_parameter('ready_swat.positions').value
        self.extended = self.node.get_parameter('extended.positions').value
        self.open = self.node.get_parameter('open.positions').value
        self.close = self.node.get_parameter('close.positions').value
        self.arm_joints = self.node.get_parameter('arm_joints.names').value
        self.hand_joints = self.node.get_parameter('hand_joints.names').value
        self.vel_scaling = self.node.get_parameter('vel_scaling').value
        self.acc_scaling = self.node.get_parameter('acc_scaling').value
        self.extended_group = self.node.get_parameter('extended.group_name').value
        self.open_group = self.node.get_parameter('open.group_name').value

        self.node.moveGroup_action_client = ActionClient(self.node, MoveGroup, 'move_action')
        self.node.executeTrajectory_action_client = ActionClient(
            self.node, ExecuteTrajectory, '/execute_trajectory'
        )
        self.node.grasp_client = ActionClient(self.node, Grasp, '/fer_gripper/grasp')

        if not self.node.moveGroup_action_client.wait_for_server(timeout_sec=60):
            raise RuntimeError('move_action action server not ready')
        if not self.node.executeTrajectory_action_client.wait_for_server(timeout_sec=60):
            raise RuntimeError('execute_trajectory action server not ready')
        if not self.node.grasp_client.wait_for_server(timeout_sec=60):
            raise RuntimeError('grasp action server not ready')

        self.cb_group = MutuallyExclusiveCallbackGroup()
        self.ik_client = self.node.create_client(
            GetPositionIK, 'compute_ik', callback_group=self.cb_group
        )
        self.cart_client = self.node.create_client(
            GetCartesianPath, 'compute_cartesian_path', callback_group=self.cb_group
        )

        self.current_jointstates = JointState()
        self.num_joints = 7
        self.joint_tol = 0.01
        self.joint_weight = 1.0

        # Avg traj time = 3 sec -> control freq = 1000 Hz -> 1 tick / ms
        # -> 2m bound box / 3000 total ticks = 0.66e-3 m/tick
        # self.cart_max_step_size = 0.66e-3
        # TODO: Make this param
        self.cart_max_step_size = 1.0
        self.max_cartesian_speed = 1.0

    def get_start_config(self, start_config):
        """
        Unload the starting configuration, or use current joint states if not given.

        Args:
            start_config (JointState, optional): The starting joint configuration.

        Returns:
            tuple: Stamp seconds, stamp nanoseconds, frame id, joint names, and joint positions.

        """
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

    async def plan_config_to_config_path(self, goal_config, start_config=None, name_config=None):
        """
        Plan and execute a path from any starting joint config to any goal joint config.

        Args:
            goal_config (JointState): The target joint configuration as a JointState message.
            start_config (JointState, optional): The starting joint configuration as a
                JointState message. If None, uses the current joint states.
            name_config (str, optional): Name of the configuration being planned
                ('ready', 'extended', 'open', 'close').

        Returns:
            The planned path as a response from the MoveGroup action server.

        """
        goal_msg = MoveGroup.Goal()

        # Setting up the Working Parameters
        goal_msg.request.workspace_parameters.header.stamp = self.node.get_clock().now().to_msg()
        goal_msg.request.workspace_parameters.header.frame_id = 'base'
        goal_msg.planning_options.plan_only = False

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
        goal_msg.request.start_state.is_diff = True

        constraints = Constraints()

        if name_config != 'open' and name_config != 'close':
            for i in range(len(self.arm_joints)):
                jc = JointConstraint()
                jc.joint_name = goal_config.name[i]
                jc.position = goal_config.position[i]
                jc.tolerance_above = self.joint_tol
                jc.tolerance_below = self.joint_tol
                jc.weight = self.joint_weight
                constraints.joint_constraints.append(jc)
        else:
            for i in range(len(self.hand_joints)):
                jc = JointConstraint()
                jc.joint_name = goal_config.name[i]
                jc.position = goal_config.position[i]
                jc.tolerance_above = self.joint_tol
                jc.tolerance_below = self.joint_tol
                jc.weight = self.joint_weight
                constraints.joint_constraints.append(jc)

        goal_msg.request.goal_constraints = [constraints]

        goal_msg.request.pipeline_id = 'ompl'

        if name_config == 'ready' or name_config == 'ready_swat' or name_config == 'extended' or name_config is None:
            goal_msg.request.group_name = 'fer_arm'
        elif name_config == 'open' or name_config == 'close':
            goal_msg.request.group_name = 'hand'

        goal_msg.request.num_planning_attempts = 10
        goal_msg.request.allowed_planning_time = 5.0
        goal_msg.request.max_velocity_scaling_factor = self.vel_scaling
        goal_msg.request.max_acceleration_scaling_factor = self.acc_scaling
        self.node.moveGroup_action_client.wait_for_server()

        self.node.get_logger().info(f'Request: {goal_msg.request}')
        self._future = await self.node.moveGroup_action_client.send_goal_async(goal_msg)

        if not self._future.accepted:
            self.node.get_logger().error('MoveGroup action goal was rejected by server!')
            empty_trajectory = RobotTrajectory()
            raise RuntimeError('MoveGroup action goal was rejected by server!')
            return empty_trajectory

        self.node.get_logger().info('Planning Accepted by MoveGroup...')
        result = (await self._future.get_result_async()).result

        if result.error_code.val != 1:
            self.node.get_logger().error(
                f'MoveGroup planning failed with error code: {result.error_code.val}'
            )
            empty_trajectory = RobotTrajectory()
            raise RuntimeError(f'MoveGroup planning failed with error code: {result.error_code}')
            return empty_trajectory

        num_points = len(result.planned_trajectory.joint_trajectory.points)
        self.node.get_logger().info(f'Planning succeeded with {num_points} trajectory points.')

        result = (await self._future.get_result_async()).result

        return result.planned_trajectory

    async def plan_to_pose_path(self, position=None, orientation=None, start_config=None):
        """
        Plan a path to any Cartisian pose.

        Args:
            position (Point, optional): Goal end effector position
            orientation (Quaternion, optional): Goal end effector orientation
            start_config (JointState, optional): JointState object of starting
                configuration. Uses current if not specified.

        Returns:
            The planned path as a response from the MoveGroup action server.

        """
        goal_position = Point()
        goal_orientation = Quaternion()
        _, _, _, _, start_joint_positions = self.get_start_config(start_config)
        if position is None and orientation is None:
            raise RuntimeError(
                'Path planning was requested without a position or orientation, '
                'must specify at least one!'
            )
        elif position is None:
            js = JointState()
            js.position = start_joint_positions
            response = await self.robot_state.getFK(js, self.node.link_names)

            goal_position.x = response[-1].pose.position.x
            goal_position.y = response[-1].pose.position.y
            goal_position.z = response[-1].pose.position.z

            goal_orientation = orientation
        elif orientation is None:
            goal_position = position

            js = JointState()
            js.position = start_joint_positions
            response = await self.robot_state.getFK(js, self.node.link_names)
            goal_orientation.x = response[-1].pose.orientation.x
            goal_orientation.y = response[-1].pose.orientation.y
            goal_orientation.z = response[-1].pose.orientation.z
            goal_orientation.w = response[-1].pose.orientation.w
        else:
            goal_position = position
            goal_orientation = orientation

        goal_pose = Pose()
        goal_pose.position = goal_position
        goal_pose.orientation = goal_orientation
        goal_config = await self.robot_state.getIK(goal_pose, 'fer_arm', self.node.link_names)
        planned_trajectory = await self.plan_config_to_config_path(
            goal_config, start_config=start_config
        )
        return planned_trajectory

    async def plan_cartesian_path(self, start_pose, goal_pose):
        """
        Plan a Cartesian path from start_pose to goal_pose.

        Args:
            start_pose (Pose): The starting pose of the end-effector
            goal_pose (Pose): The desired goal pose of the end-effector
        Returns:
            The planned Cartesian path as a response from the Cartesian path service.

        """
        # stamp = self.node.get_clock().now().to_msg()
        # start_request = GetPositionIK.Request()
        # start_msg = start_request.ik_request
        # start_msg.group_name = 'fer_arm'

        # start_msg.pose_stamped.header.stamp = stamp
        # start_msg.pose_stamped.pose.position = start_pose.position
        # start_msg.pose_stamped.pose.orientation = start_pose.orientation
        # start_msg.robot_state.joint_state = self.robot_state.joint_state
        # start_msg.pose_stamped.header.frame_id = self.robot_state.frame
        # start_msg.ik_link_name = self.node.link_names[-1]

        # self.node.get_logger().info('About to request planning')
        # future_response = await self.ik_client.call_async(start_request)

        # if future_response.error_code.val != 1:
        #     raise RuntimeError(f'IK failed: {future_response.error_code.val}')

        # start_config = future_response.solution.joint_state
        self.node.get_logger().info('Inside Cartesian path!')
        start_config = self.robot_state.joint_state

        request = GetCartesianPath.Request()
        request.header.frame_id = self.robot_state.frame
        request.group_name = 'fer_arm'
        request.start_state.joint_state = start_config
        request.start_state.is_diff = True
        request.waypoints = [goal_pose]
        request.max_step = self.cart_max_step_size
        request.max_cartesian_speed = self.max_cartesian_speed
        request.max_velocity_scaling_factor = self.vel_scaling
        request.max_acceleration_scaling_factor = self.acc_scaling


        request.avoid_collisions = True

        self.node.get_logger().info(f'Cartesian Request: {request}')

        response = await self.cart_client.call_async(request)

        self.node.get_logger().info(
            f'Cartesian Joint Trajectory:\n{response.solution.joint_trajectory}'
        )

        self.node.get_logger().info(
            f'Cartesian Error Code: {response.error_code.val}'
        )

        self.node.get_logger().info(
            f'Cartesian Fraction: {response.fraction:.3f}'
        )

        return response.solution

    async def plan_path_config(self, start_pose, named_config):
        """
        Plan a trajectory from a starting pose to a named configuration.

        Args:
            start_pose (Pose): The starting pose of the end-effector.
            named_config (str): The target named configuration ('ready', 'extended',
                'open', 'close').

        Returns:
            The planned trajectory (RobotTrajectory).

        """
        stamp = self.node.get_clock().now().to_msg()
        # Both the arm and hand named configs use the arm IK as starting pose
        start_config = await self.robot_state.getIK(
            start_pose, self.extended_group, self.node.link_names
        )  # , self.node.link_names[:-len(self.node.hand_link_names)])
        goal_config = JointState()

        if named_config == 'ready':
            goal_config = JointState()
            goal_config.header.stamp = stamp
            goal_config.header.frame_id = 'base'
            goal_config.name = self.arm_joints
            goal_config.position = self.ready
        elif named_config == 'ready_swat':
            goal_config = JointState()
            goal_config.header.stamp = stamp
            goal_config.header.frame_id = 'base'
            goal_config.name = self.arm_joints
            goal_config.position = self.ready_swat

        elif named_config == 'extended':
            goal_config.header.stamp = stamp
            goal_config.header.frame_id = 'base'
            goal_config.name = self.arm_joints
            goal_config.position = self.extended

        elif named_config == 'open':
            goal_config.header.stamp = stamp
            goal_config.header.frame_id = 'base'
            goal_config.name = self.hand_joints
            goal_config.position = self.open

        elif named_config == 'close':
            goal_config.header.stamp = stamp
            goal_config.header.frame_id = 'base'
            goal_config.name = self.hand_joints
            goal_config.position = self.close

        planned_trajectory = await self.plan_config_to_config_path(
            goal_config, start_config, named_config
        )
        return planned_trajectory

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

    async def Grasp(self, width=0.03, speed=0.05, force=10.0):
        """
        Grasp an object with the gripper.

        Args:
            width (float, optional): Width of the object, in meters.
            speed (float, optional): Closing speed, in meters per second.
            force (float, optional): Grasping force, in newtons.

        Returns:
            bool: True if the grasp succeeded.

        """
        goal = Grasp.Goal()
        goal.width = width
        goal.speed = speed
        goal.force = force

        goal.epsilon.inner = 0.005
        goal.epsilon.outer = 0.005

        goal_handle = await self.node.grasp_client.send_goal_async(goal)
        result = await goal_handle.get_result_async()
        return result.result.success
