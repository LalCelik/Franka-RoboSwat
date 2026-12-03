import math
from rclpy.node import Node
import rclpy
from nav_msgs.msg import Path
from robotcontrol.motion_planning_interface import MotionPlanningInterface
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

class Interceptor(Node):
    def __init__(self):
        super().__init__('interceptor')

        self.traj_sub = self.create_subscription(Path, '/ball_trajectory/wls_path', self.traj_callback, 10)

        self.y_plane = 0
        self.goal_pos = PoseStamped()

        self.motion_interface = MotionPlanningInterface(self)

        self.callback_group = MutuallyExclusiveCallbackGroup()

        self.motion_interface = MotionPlanningInterface(self)

    def traj_callback(self, msg):
        close_value = []

        pose_msg = msg.poses
        for i in range(len(pose_msg)):
            if (math.isclose(pose_msg[i].pose.y, self.y_plane, rel_tol=0.01, abs_tol=0.0)):
                # move to that pose
                # change the quartenion
                self.goal.pose = pose_msg[i].pose
                # keep the same quartenion as the ready position: 0.924, -0.383, -0.000, -0.000
                self.goal.pose.orientation.x = 0.924
                self.goal.pose.orientation.y = -0.383
                self.goal.pose.orientation.z = -0.000
                self.goal.pose.orientation.w = -0.000
        self.move_to_goal()
                # command to move to the x, y, z

    async def move_to_goal(self):
        goal_traj = await self.motion_interface.plan(
                    start=None, goal=self.goal, cartesian=True
                )
        await self.motion_interface.execute(goal_traj)
        await self.delay(2.0)
