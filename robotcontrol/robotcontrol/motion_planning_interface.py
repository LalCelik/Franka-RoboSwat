
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState

from .robot_state import RobotState
from .motion_planner import MotionPlanner
from .planning_scene import PlanningScene

class MotionPlanningInterface():

    def __init__(self, node):
        self.node = node
        self.link_names = self.node.link_names
        self.state = RobotState(node)       # Must create first
        self.scene = PlanningScene(node)
        self.planner = MotionPlanner(node, self.state)
        pass

    # TODO link names passed in here self.node.declareparameter\

    def load_scene(self, obj_dict):
        """
        Initializing the scene at the beginning of the node
        val = (pose, size)
        pose is type Pose -> Pose[] primitive_poses 
        size is type tuple -> dimentions float64[]
        """
        for (key, val) in obj_dict.items():
            self.scene.add_box(key, val[0], val[1])

    async def open_gripper(self):
        """Open the gripper."""
        start_pose = await self.ik(pose=None, group_name="hand", link_names=self.link_names)
        self.planner.plan_path_config(start_pose, "open")

    async def close_gripper(self):
        """Close the gripper."""
        start_pose = await self.ik(pose=None, group_name="hand", link_names=self.link_names)
        self.planner.plan_path_config(start_pose, "close")

    async def ready(self):
        """Move to ready position."""
        start_pose = await self.ik(pose=None, group_name="fer_arm", link_names=self.link_names)
        self.planner.plan_path_config(start_pose, "ready")

    async def extended(self):
        """Close the gripper."""
        start_pose = await self.ik(pose=None, group_name="fer_arm", link_names=self.link_names)
        self.planner.plan_path_config(start_pose, "extended")

    async def execute(self, trajectory):
        """Execute a given trajectory"""
        future = await self.planner.execute_trajectory(trajectory)
        return future

    async def plan(self, start=None, goal=None, cartesian=False):
        """
        Plan a trajectory, as specified
        """

        if isinstance(goal, JointState):
            # Plan config to config
            if not isinstance(start, JointState):
                # TODO Should we allow this
                raise RuntimeError("start must be type JointState if goal is type JointState.")
            elif cartesian:
                raise RuntimeError("start and goal state must be type Pose for cartesian path planning.")
            pass
        elif isinstance(goal, Pose):
            # Plan pose to pose
            if not isinstance(start, Pose):
                # TODO Should we allow this
                raise RuntimeError("start must be type Pose if goal is type Pose.")
            else:
                if cartesian:
                    planned_trajectory = await self.planner.plan_path_cartesian(start, goal)
                else:
                    planned_trajectory = await self.planner.plan_path_pose(start, goal)
            pass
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

    async def get_ik(self, pose):
        return (await self.state.getIK(pose, group_name="fer_arm", link_names=self.link_names))

    async def get_fk(self, config):
        return (await self.state.getIK(config, link_names=self.link_names))

    def awesome():
        print('awesome') # yay