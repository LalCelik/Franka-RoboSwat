import math
from rclpy.node import Node
import rclpy
from nav_msgs.msg import Path
from robotcontrol.motion_planning_interface import MotionPlanningInterface
from geometry_msgs.msg import TransformStamped, Pose
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

class Interceptor(Node):
    def __init__(self):
        super().__init__('interceptor')

        self.traj_sub = self.create_subscription(Path, '/ball_trajectory/wls_path', self.traj_callback, 10)

        self.y_plane = 0
        self.goal = None

        self.motion_interface = MotionPlanningInterface(self)

        self.callback_group = MutuallyExclusiveCallbackGroup()

        self.tf_static_broadcaster = StaticTransformBroadcaster(self)

        # TODO: have a parameter that calls a config file of the camera_link 
        self.declare_parameter('camera_link_position', [1.132, 0.811, 0.325]) # add defaults
        self.camera_link_position = self.get_parameter('camera_link_position').value

        self.declare_parameter('camera_link_orientation', [0.330, 0.618, -0.629, -0.338]) # add defaults
        self.camera_link_orientation = self.get_parameter('camera_link_orientation').value

        self.base_to_camera()

    def base_to_camera(self):
        """Broadcast a static transform from the base to the camera_link"""
        t = TransformStamped()

        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base'
        t.child_frame_id = 'camera_link'

        t.transform.translation.x = float(self.camera_link_position[0])
        t.transform.translation.y = float(self.camera_link_position[1])
        t.transform.translation.z = float(self.camera_link_position[2])
        t.transform.rotation.x = float(self.camera_link_orientation[0])
        t.transform.rotation.y = float(self.camera_link_orientation[1])
        t.transform.rotation.z = float(self.camera_link_orientation[2])
        t.transform.rotation.w = float(self.camera_link_orientation[3])

        self.tf_static_broadcaster.sendTransform(t)

    async def traj_callback(self, msg):

        self.get_logger().info('Received a path!!!')
        # close_value = []
        self.goal = None

        pose_msg = msg.poses

        tolerance = 0.5
        for i in range(len(pose_msg)):
            if (math.isclose(pose_msg[i].pose.position.y, self.y_plane, rel_tol=0.0, abs_tol=tolerance)):
                # move to that pose
                # change the quartenion
                self.get_logger().info('Foound a point close to y=0 plane on the path')
                self.goal = Pose()
                self.goal.position = pose_msg[i].pose.position
                # keep the same quartenion as the ready position: 0.924, -0.383, -0.000, -0.000
                self.goal.orientation.x = 0.924
                self.goal.orientation.y = -0.383
                self.goal.orientation.z = -0.000
                self.goal.orientation.w = -0.000
                break

        if self.goal is not None:
            self.get_logger().info("Found a point close to the y=0 plane in the threshold hold set")
            self.get_logger().info("Moving robot!")
            await self.move_to_goal()
                # command to move to the x, y, z

        self.get_logger().info("No point close to the y=0 plane in the threshold hold set")

    async def move_to_goal(self):
        goal_traj = await self.motion_interface.plan(
                    start=None, goal=self.goal, cartesian=True
                )
        await self.motion_interface.execute(goal_traj)
        # await self.delay(2.0)


def main(args=None):

    rclpy.init(args=args)

    node = Interceptor()

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)


    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()