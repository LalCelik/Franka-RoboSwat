"""
Test the MotionPlanningInterface by moving the robot from one pose to another.

See MotionPlanningInterface and contained RobotState, MotionPlanner, and PlanningScene
classes for detailed breakdown of ROS2 communications.

SERVICES:
  + pose_to_pose (Empty): Run the pose to pose movement test

Parameters:
  + None directly. The contained MotionPlanningInterface reads the named configurations,
    joint names, and link names.

PUBLISHERS:
  + None

"""

from geometry_msgs.msg import Point
from geometry_msgs.msg import Pose
from geometry_msgs.msg import Quaternion
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from robotcontrol.motion_planning_interface import MotionPlanningInterface
from std_srvs.srv import Empty


def d2r(deg):
    """
    Convert degrees to radians.

    Args:
        deg (float): Angle in degrees.

    Returns:
        float: Angle in radians.

    """
    import math

    return deg * math.pi / 180.0


class MPITester(Node):
    """
    Node for testing the MotionPlanningInterface.

    Attributes:
        callback_group (MutuallyExclusiveCallbackGroup): Callback group of the test service.
        pose_to_pose_srv (rclpy.service.Service): The pose to pose test service.
        pose_to_pose_goal (Pose): Goal end-effector pose of the test.
        mpi (MotionPlanningInterface): Planning, scene, and robot state interface that
            shares this node.
        num_joints (int): Number of arm joints.

    """

    def __init__(self):
        """
        Create the pose to pose test service and the motion planning interface.

        Raises:
            RuntimeError: If the move_group action servers are not available.

        """
        super().__init__('mpi_tester')
        self.callback_group = MutuallyExclusiveCallbackGroup()
        self.pose_to_pose_srv = self.create_service(
            Empty,
            'pose_to_pose',
            self.pose_to_pose_callback,
            callback_group=self.callback_group,
        )

        self.pose_to_pose_goal = Pose()
        self.pose_to_pose_goal.position = Point()
        self.pose_to_pose_goal.position.x = 0.0
        self.pose_to_pose_goal.position.y = 0.6
        self.pose_to_pose_goal.position.z = 0.4
        self.pose_to_pose_goal.orientation = Quaternion()

        self.mpi = MotionPlanningInterface(self)

        self.num_joints = 7

    async def pose_to_pose_callback(self, request, response):
        """
        Move to the ready configuration, then plan and execute a move to the goal pose.

        Args:
            request (Empty.Request): Empty service request.
            response (Empty.Response): Empty service response.

        Returns:
            Empty.Response: The empty service response.

        Raises:
            RuntimeError: If the execution goal is rejected.

        """
        await self.mpi.go_to_ready()
        pose_to_pose_traj = await self.mpi.plan(
            start=None, goal=self.pose_to_pose_goal, cartesian=False
        )
        goal_handle, result_response = await self.mpi.execute(pose_to_pose_traj)

        if not goal_handle.accepted:
            raise RuntimeError('Goal rejected')

        # result = result_response.result
        # status = result_response.status

        return response


def main(args=None):
    """
    Run the MPITester node.

    Args:
        args (list[str], optional): Command-line arguments passed to rclpy.
            Defaults to None.

    """
    rclpy.init(args=args)
    node = MPITester()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
