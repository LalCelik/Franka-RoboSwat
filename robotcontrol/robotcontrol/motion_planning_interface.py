from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState

from .robot_state import RobotState
from .motion_planner import MotionPlanner
from .planning_scene import PlanningScene

# Bug fixes
# Needed to return planned trajectory from plan to named config
# Needed to actually execute trajectory for named config planning helpers
# Do not need to do IK in 'hand' planning group because the links have no pose. Needs to use arm IK still

class MotionPlanningInterface():

    def __init__(self, node):

        self.node = node
        self.declare_parameters()
        self.ready = self.node.get_parameter('ready.positions').value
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
        for config in ['ready', 'extended', 'open', 'close']:
            # if not self.node.has_parameter(name):
            self.node.declare_parameter(f'{config}.group_name', '')
            self.node.declare_parameter(f'{config}.names', [''])
            self.node.declare_parameter(f'{config}.positions', [0.0])
        self.node.declare_parameter('arm_joints.names', [''])
        self.node.declare_parameter('hand_joints.names', [''])
        self.node.declare_parameter('link_names', [''])
        self.node.declare_parameter('hand_link_names', [''])

    # def load_scene(self, obj_dict):
    #     """
    #     Initializing the scene at the beginning of the node
    #     val = (pose, size)
    #     pose is type Pose -> Pose[] primitive_poses
    #     size is type tuple -> dimentions float64[]
    #     """
    #     for (key, val) in obj_dict.items():
    #         self.scene.add_box(key, val[0], val[1])

    async def load_scene(self):
        await self.scene.load_scene()

    async def open_gripper(self):
        """Open the gripper."""
        start_pose = (await self.get_fk(config=None))[-1].pose
        traj = await self.planner.plan_path_config(start_pose, "open")
        await self.execute(traj)
        # self.node.get_logger().info(f"open gripper future: {traj}")

    async def close_gripper(self):
        """Close the gripper."""
        start_pose = (await self.get_fk(config=None))[-1].pose
        traj = await self.planner.plan_path_config(start_pose, "close")
        await self.execute(traj)
        # self.node.get_logger().info(f"close gripper future: {traj}")

    async def go_to_ready(self):
        """Move to ready position."""
        start_pose = (await self.get_fk(config=None))[-1].pose
        traj = await self.planner.plan_path_config(start_pose, "ready")
        await self.execute(traj)
        # self.node.get_logger().info(f"ready future: {traj}")

    async def go_to_extended(self):
        """Move to extended position."""
        start_pose = (await self.get_fk(config=None))[-1].pose
        traj = await self.planner.plan_path_config(start_pose, "extended")
        await self.execute(traj)
        # self.node.get_logger().info(f"extended future: {traj}")

    async def execute(self, trajectory):
        """Execute a given trajectory"""
        future = await self.planner.execute_trajectory(trajectory)
        return future

    async def plan(self, start=None, goal=None, cartesian=False):
        """
        Plan a trajectory, as specified.
        """

        # Get current end-effector pose if no start is provided
        if start is None:
            start = (await self.get_fk(config=None))[-1].pose

        # Goal is a joint configuration
        if isinstance(goal, JointState):

            # Convert starting pose to joint configuration if needed
            if isinstance(start, Pose):
                start = await self.get_ik(start, self.arm_group_name)

            planned_trajectory = await self.planner.plan_config_to_config_path(
                goal, start
            )

        # Goal is a Cartesian pose
        elif isinstance(goal, Pose):

            if cartesian:
                # Cartesian planner expects start and goal as Pose
                if isinstance(start, JointState):
                    start = (await self.get_fk(start))[-1].pose

                planned_trajectory = await self.planner.plan_cartesian_path(
                    start, goal
                )

            else:
                # OMPL planner expects a joint-space start configuration
                if isinstance(start, Pose):
                    start = await self.get_ik(start, self.arm_group_name)

                planned_trajectory = await self.planner.plan_to_pose_path(
                    goal.position,
                    goal.orientation,
                    start
                )

        else:
            raise TypeError(f"Unsupported goal type: {type(goal)}")

        return planned_trajectory

    async def add_object(self, name, size, pose):
        await self.scene.add_box(name, size, pose)
        self.node.get_logger().info(f"Object {name} added at {pose}")

    async def remove_object(self, name):
        await self.scene.remove_box(name)
        self.node.get_logger().info(f"Object {name} removed")

    async def attach_obj(self, name):
        await self.scene.attach_box(name)
        self.node.get_logger().info(f"Object attached: {name}")

    async def detach_obj(self, name):
        await self.scene.detach_box(name)
        self.node.get_logger().info(f"Object dettached: {name}")

    async def get_ik(self, pose, group_name):
        return (await self.state.getIK(pose, group_name, link_names=self.link_names))

    async def get_fk(self, config=None):
        return (await self.state.getFK(config, link_names=self.link_names))

    def awesome():
        print('awesome') # yay

    async def grasp(self):
        return await self.planner.Grasp(width=0.03, speed=0.05, force=10.0)
