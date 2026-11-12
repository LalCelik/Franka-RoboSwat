"""
Make the robot pick up an object.

See MotionPlanningInterface and contained RobotState, MotionPlanner, and PlanningScene
classes for detailed breakdown of ROS2 communications.

SERVICES:
  + pick (Empty): Run the object pick-up movement sequence

Parameters:
  + scene.target.size, scene.target.position (double array): Size and center [x, y, z] of
    the target, in meters
  + scene.obstacle.size, scene.obstacle.position (double array): Size and center [x, y, z]
    of the obstacle, in meters

"""

from copy import deepcopy

from geometry_msgs.msg import Pose
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.task import Future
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


class Picker(Node):
    """Node that picks up an object and moves it to the other side of an obstacle."""

    def __init__(self):
        """Create the pick service and the motion planning interface."""
        super().__init__('picker')
        # TODO
        # self.MotionPlanningInterface
        self.callback_group = MutuallyExclusiveCallbackGroup()
        self.pick_srv = self.create_service(
            Empty, 'pick', self.pick_callback, callback_group=self.callback_group
        )

        self.motion_interface = MotionPlanningInterface(self)

        self.num_joints = 7  # TODO: Get dynamically
        self.is_scene_loaded = False

    async def pick_callback(self, request, response):
        """
        Run the pick sequence when the pick service is called.

        Args:
            request (Empty.Request): Empty service request.
            response (Empty.Response): Empty service response.

        Returns:
            Empty.Response: The empty service response.

        """
        # load the scene from the yaml
        if not self.is_scene_loaded:
            await self.motion_interface.scene.load_scene()
            self.get_logger().info('loaded scene')
            self.is_scene_loaded = True

        await self.move_pick_node()
        await self.motion_interface.open_gripper()

        self.get_logger().info('Gripper is open')
        return response

    async def move_pick_node(self):
        """Move the arm through the pick sequence."""
        self.target_size = self.get_parameter('scene.target.size').value
        self.target_pos = self.get_parameter('scene.target.position').value

        self.obstacle_size = self.get_parameter('scene.obstacle.size').value
        self.obstacle_pos = self.get_parameter('scene.obstacle.position').value

        # current robot position for the current z position
        curr_pose = await self.motion_interface.get_fk()

        # Moves the arm directly above the object
        x, y, _ = self.target_pos
        pose_above_box = Pose()
        pose_above_box.position.x = x
        pose_above_box.position.y = y
        pose_above_box.position.z = curr_pose[-1].pose.position.z

        # get current orientation
        pose_above_box.orientation = curr_pose[-1].pose.orientation

        above_traj = await self.motion_interface.plan(
            start=None, goal=pose_above_box, cartesian=True
        )
        await self.motion_interface.execute(above_traj)
        await self.delay(2.0)

        # Opens the gripper
        await self.motion_interface.open_gripper()
        await self.delay(2.0)

        # Moves directly downwards until the object is between the grippers
        # add the x offset based on box height
        # check if this is z
        pose_with_box = deepcopy(pose_above_box)
        pose_with_box.position.z = 0.18

        move_down_traj = await self.motion_interface.plan(
            start=None, goal=pose_with_box, cartesian=True
        )
        await self.motion_interface.execute(move_down_traj)
        await self.delay(2.0)

        # Closes the grippers
        # success = await self.motion_interface.grasp()
        await self.delay(2.0)
        await self.motion_interface.attach_obj('target')
        self.get_logger().info('Target attached')

        # Lifts the object slightly off the table
        pose_hold_box = deepcopy(pose_with_box)
        pose_hold_box.position.z = pose_with_box.position.z + 0.15  # check this value

        lift_traj = await self.motion_interface.plan(
            start=None, goal=pose_hold_box, cartesian=True
        )
        await self.motion_interface.execute(lift_traj)
        await self.delay(2.0)

        # Moves the object to the other side of the obstacle
        y_pos = 0.5
        pose_end_goal = deepcopy(pose_hold_box)
        pose_end_goal.position.y = y_pos

        obstacle_plan_traj = await self.motion_interface.plan(
            start=None, goal=pose_end_goal, cartesian=False
        )
        await self.motion_interface.execute(obstacle_plan_traj)
        await self.delay(2.0)

        # Releases the object and detaches the rectangle
        await self.motion_interface.open_gripper()
        await self.delay(6.0)

        await self.motion_interface.detach_obj('target')

    async def delay(self, seconds):
        """
        Wait for a duration without blocking the executor.

        Args:
            seconds (float): Time to wait, in seconds.

        """
        future = Future()

        timer = self.create_timer(seconds, lambda: future.set_result(True))

        await future
        timer.cancel()
        timer.destroy()


def main(args=None):
    """
    Run the picker node.

    Args:
        args (list[str], optional): Command-line arguments passed to rclpy.

    """
    rclpy.init(args=args)
    node = Picker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
