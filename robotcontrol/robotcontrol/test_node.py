"""
Make the robot pick up an object.

Parameters:
  +

SERVICES:
  + pose_to_pose (Empty): Run the pose to pose movement test

PUBLISHERS:
  +

"""
from geometry_msgs.msg import Point, Quaternion, Pose
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Empty
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from sensor_msgs.msg import JointState

# from robotcontrol.motion_planner import MotionPlanner
# from robotcontrol.planning_scene import PlanningScene
# from robotcontrol.robot_state import RobotState

from robotcontrol.motion_planning_interface import MotionPlanningInterface

def d2r(deg):
    """Convert degrees to radians."""
    import math
    return deg * math.pi / 180.0

class MPITester(Node):
    """Node for testing the MotionPlanningInterface."""

    def __init__(self):
        super().__init__("mpi_tester")
        # TODO
        # self.MotionPlanningInterface
        self.callback_group = MutuallyExclusiveCallbackGroup()
        self.pose_to_pose_srv = self.create_service(Empty, "pose_to_pose", self.pose_to_pose_callback, callback_group = self.callback_group)

        self.pose_to_pose_goal = Pose()
        self.pose_to_pose_goal.position = Point()
        self.pose_to_pose_goal.position.x = 0.0
        self.pose_to_pose_goal.position.y = 0.6
        self.pose_to_pose_goal.position.z = 0.4
        self.pose_to_pose_goal.orientation = Quaternion()

        self.mpi = MotionPlanningInterface(self)

        self.num_joints = 7    # TODO: Get dynamically

    async def pose_to_pose_callback(self, request, response):
        await self.mpi.go_to_ready()
        pose_to_pose_traj = await self.mpi.plan(start=None, goal=self.pose_to_pose_goal, cartesian=False)
        goal_handle, result_response = await self.mpi.execute(pose_to_pose_traj)

        if not goal_handle.accepted:
            raise RuntimeError("Goal rejected")

        result = result_response.result
        status = result_response.status
        # self.get_logger().info(f"Pose to pose result: {result}, status: {status}")
        
        return response


def main(args=None):
    rclpy.init(args=args)
    node = MPITester()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
