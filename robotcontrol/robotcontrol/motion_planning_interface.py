"""
A motion planning interface for the robot (scene management, trajectory planning, and execution.).

Parameters:
  + ready (list): The joint positions for the ready configuration.
  + extended (list): The joint positions for the extended configuration.
  + open (list): The joint positions for the open gripper configuration.
  + close (list): The joint positions for the closed gripper configuration.
  + arm_joints (list): The names of the arm joints.
  + hand_joints (list): The names of the hand joints.
  + arm_group_name (str): The name of the arm joint group.
  + hand_link_names (list): The names of the hand links.
  + link_names (list): The names of all relevant links.

"""

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState

from .motion_planner import MotionPlanner
from .planning_scene import PlanningScene
from .robot_state import RobotState


class MotionPlanningInterface:
    """
    Interface for motion planning, including scene management, trajectory planning, and execution.

    Args:
        node: The ROS2 node used for communication and parameter retrieval.

    """

    def __init__(self, node):
        """Create the robot state, planning scene, and motion planner."""
        self.node = node
        self.declare_parameters()
        self.ready = self.node.get_parameter('ready.positions').value
        self.ready_swat = self.node.get_parameter('ready_swat.positions').value
        self.extended = self.node.get_parameter('extended.positions').value
        self.open = self.node.get_parameter('open.positions').value
        self.close = self.node.get_parameter('close.positions').value
        self.arm_joints = self.node.get_parameter('arm_joints.names').value
        self.hand_joints = self.node.get_parameter('hand_joints.names').value
        self.arm_group_name = self.node.get_parameter('ready.group_name').value
        self.hand_link_names = self.node.get_parameter('hand_link_names').value
        self.link_names = self.node.get_parameter('link_names').value
        self.node.link_names = self.link_names
        self.node.hand_link_names = self.hand_link_names

        self.state = RobotState(node)
        self.scene = PlanningScene(node)
        self.planner = MotionPlanner(node, self.state)

    def declare_parameters(self):
        """Declare necessary ROS2 parameters."""
        for config in ['ready','ready_swat', 'extended', 'open', 'close']:
            self.node.declare_parameter(f'{config}.group_name', '')
            self.node.declare_parameter(f'{config}.names', [''])
            self.node.declare_parameter(f'{config}.positions', [0.0])
        self.node.declare_parameter('arm_joints.names', [''])
        self.node.declare_parameter('hand_joints.names', [''])
        self.node.declare_parameter('link_names', [''])
        self.node.declare_parameter('hand_link_names', [''])
        

    async def load_scene(self):
        """Load the planning scene."""
        await self.scene.load_scene()

    async def move_to_named_config(self, name):
        """Execute named trajectory, and wait until  execution is done."""
        start_pose = (await self.get_fk(config=None))[-1].pose
        self.node.get_logger().info(f'Start_pose: {start_pose}')
        traj = await self.planner.plan_path_config(start_pose, name)
        await self.execute(traj)

        return traj

    async def open_gripper(self):
        """Open the gripper."""
        await self.move_to_named_config('open')

    async def close_gripper(self):
        """Close the gripper."""
        await self.move_to_named_config('close')

    async def go_to_ready(self):
        """Move to ready position."""
        await self.move_to_named_config('ready')

    async def go_to_ready_swat(self):
        """Move to ready position."""
        await self.move_to_named_config('ready_swat')

    async def go_to_extended(self):
        """Move to extended position."""
        await self.move_to_named_config('extended')

    async def execute(self, trajectory):
        """
        Execute a given trajectory.

        Args:
            trajectory (RobotTrajectory): The planned trajectory to be executed.

        Returns:
            goal_handle: The handle to the goal sent to the action server.
            result: The result returned by the action server.

        """
        goal_handle = await self.planner.execute_trajectory(trajectory)
        self.node.get_logger().info(f'Goal_Handle: {goal_handle}')
        if not goal_handle.accepted:
            raise RuntimeError('Ready trajectory goal rejected')

        result = await goal_handle.get_result_async()
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'Ready trajectory did not succeed: {result.status}')
        return goal_handle, result

    async def plan(self, start=None, goal=None, cartesian=False):
        """
        Plan a trajectory, and return the planned trajectory.

        Args:
            start (Pose, JointState): The starting pose or joint configuration.
            goal (Pose, JointState): The goal pose or joint configuration.
            cartesian (bool): Whether to use Cartesian planning.

        Returns:
            The planned trajectory (RobotTrajectory).

        """
        # Get current end-effector pose if no start is provided
        if start is None:
            start = (await self.get_fk(config=None))[-1].pose

        # Goal is a joint configuration
        self.node.get_logger().info('About to call cartesian path function')
        if isinstance(goal, JointState):
            # Convert starting pose to joint configuration if needed
            if isinstance(start, Pose):
                start = await self.get_ik(start, self.arm_group_name)

            planned_trajectory = await self.planner.plan_config_to_config_path(goal, start)
        # Goal is a Cartesian pose
        elif isinstance(goal, Pose):
            if cartesian:
                # Cartesian planner expects start and goal as Pose
                if isinstance(start, JointState):
                    start = (await self.get_fk(start))[-1].pose
                planned_trajectory = await self.planner.plan_cartesian_path(start, goal)
            else:
                # OMPL planner expects a joint-space start configuration
                if isinstance(start, Pose):
                    start = await self.get_ik(start, self.arm_group_name)

                planned_trajectory = await self.planner.plan_to_pose_path(
                    goal.position, goal.orientation, start
                )
        else:
            raise TypeError(f'Unsupported goal type: {type(goal)}')
        return planned_trajectory

    async def add_object(self, name, size, pose):
        """Add an object to the planning scene."""
        await self.scene.add_box(name, size, pose)
        self.node.get_logger().info(f'Object {name} added at {pose}')

    async def remove_object(self, name):
        """Remove an object from the planning scene."""
        await self.scene.remove_box(name)
        self.node.get_logger().info(f'Object {name} removed')

    async def attach_obj(self, name):
        """Attach an object to the robot's end-effector."""
        await self.scene.attach_box(name)
        self.node.get_logger().info(f'Object attached: {name}')

    async def detach_obj(self, name):
        """Detach an object from the robot's end-effector."""
        await self.scene.detach_box(name)
        self.node.get_logger().info(f'Object dettached: {name}')

    async def get_ik(self, pose, group_name):
        """Get the inverse kinematics solution for a given pose and group."""
        return await self.state.getIK(pose, group_name, link_names=self.link_names)

    async def get_fk(self, config=None):
        """Get the forward kinematics for a given joint configuration."""
        return await self.state.getFK(config, link_names=self.link_names)

    async def grasp(self):
        """Perform a grasp action with the robot's gripper."""
        return await self.planner.Grasp(width=0.03, speed=0.05, force=10.0)
