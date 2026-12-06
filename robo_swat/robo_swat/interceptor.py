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

        self.callback_group = MutuallyExclusiveCallbackGroup()
        self.traj_sub = self.create_subscription(Path, '/ball_trajectory/wls_path', self.traj_callback, 10, callback_group=self.callback_group)

        self.y_plane = 0
        self.goal = None

        self.motion_interface = MotionPlanningInterface(self)
        self.tf_static_broadcaster = StaticTransformBroadcaster(self)

        # TODO: have a parameter that calls a config file of the camera_link 
        self.declare_parameter('camera_link_position', [1.132, 0.811, 0.325]) # add defaults
        self.camera_link_position = self.get_parameter('camera_link_position').value

        self.declare_parameter('camera_link_orientation', [0.330, 0.618, -0.629, -0.338]) # add defaults
        self.camera_link_orientation = self.get_parameter('camera_link_orientation').value

        self.base_to_camera()
        self.is_scene_loaded = False

        self.startup_timer = self.create_timer(1.0, self.startup, callback_group=self.callback_group)

    async def startup(self):
        '''Runs once, one second after the node starts'''
        self.startup_timer.cancel()
        await self.motion_interface.scene.load_scene()
        self.is_scene_loaded = True
        self.get_logger().info('Scene loaded')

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
        if not self.is_scene_loaded:
            self.get_logger().warning('Scene not loaded yet :()')
            return
            # await self.motion_interface.scene.load_scene()
            # await self.motion_interface.load_scene()
            # self.is_scene_loaded = True

        self.get_logger().info('Received a path!!!')
        # close_value = []
        self.goal = None

        pose_msg = msg.poses

        tolerance = 0.1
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
            await self.move_to_goal()
                # command to move to the x, y, z

        self.get_logger().info("No point close to the y=0 plane in the threshold hold set")

    async def move_to_goal(self):
        self.get_logger().info("Planning path!")
        goal_traj = await self.motion_interface.plan(
                    start=None, goal=self.goal, cartesian=True
                )
        self.get_logger().info("Executing trajectory!")
        await self.motion_interface.execute(goal_traj)


def main(args=None):
    """
    Run the picker node.

    Args:
        args (list[str], optional): Command-line arguments passed to rclpy.

    """
    rclpy.init(args=args)
    node = Interceptor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()