"""
Calibration tester node

SUBSCRIBERS:
  + /projectile/points (PointStamped): The 3D coordinates of the detected projectile.

Parameters:
  + scene.target.size, scene.target.position (double array): Size and center [x, y, z] of
    the target, in meters
  + scene.obstacle.size, scene.obstacle.position (double array): Size and center [x, y, z]
    of the obstacle, in meters

"""

from copy import deepcopy

from geometry_msgs.msg import Pose, PointStamped
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.task import Future
from robotcontrol.motion_planning_interface import MotionPlanningInterface
from std_srvs.srv import Empty
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer,TransformListener, TransformException
import tf2_geometry_msgs 
import numpy as np
from visualization_msgs.msg import Marker
import math
from tf_transformations import (
    concatenate_matrices,
    inverse_matrix,
    quaternion_from_matrix,
    quaternion_matrix,
    translation_from_matrix,
    translation_matrix,
)

def d2r(deg):
    """
    Convert degrees to radians.
    Args:
        deg (float): Angle in degrees.

    Returns:
        float: Angle in radians.
    """
    return deg * math.pi / 180.0

class CalibrationTester(Node):
    """Node that tests the calibration by interacting with the scene and projectile points."""

    def __init__(self):
        super().__init__('calibration_tester')

        self.num_joints = 7  # TODO: Get dynamically
        self.is_scene_loaded = False

        # self._projectile_sub = self.create_subscription(
        #     PointStamped, '/projectile/points', self.projectile_callback, 10
        # )
        self.point_pub = self.create_publisher(
            Marker,
            '/projectile/world_points',
            10,
        )
        
        # self.tag_transform = self.declare_parameter('camera_color_optical_frame_to_tag.translation', [0.0,0.0,0.0]).value
        # self.tag_rotation = self.declare_parameter('camera_color_optical_frame_to_tag.rotation', [0.0,0.0,0.0,1.0]).value

        self.tf_static_broadcaster = StaticTransformBroadcaster(self)
        self.create_base_to_camera()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer,self)

        # TODO: Solve for world to camera transform based on loaded calibration and known transform to tag from world 
    
    def create_base_to_camera(self):
        base_to_tag = np.array([
            [0.0,  0.0, 1.0,  0.076],
            [1.0,  0.0,  0.0,  0.0],
            [0.0, 1.0,  0.0, 0.0675],
            [0.0,  0.0,  0.0,  1.0],
        ])
        
        cl_cop = np.array([
            [0.001,-0.001,1.000,-0.000],
            [-1.000,0.012,0.001,0.015],
            [-0.012,-1.000,-0.001,0.000],
            [0.000,0.000,0.000,1.000]
        ])
# - Translation: [-0.238, 0.291, 1.508]
# - Rotation: in Quaternion (xyzw) [-0.979, -0.002, 0.203, -0.032]
# - Rotation: in RPY (radian) [3.073, 0.409, -0.010]
# - Rotation: in RPY (degree) [176.096, 23.443, -0.546]
# - Matrix:
#   0.917  0.018 -0.398 -0.238
#  -0.009 -0.998 -0.064  0.291
#  -0.398  0.062 -0.915  1.508
#   0.000  0.000  0.000  1.000

        """
        from_frame_rel = 'camera_color_optical_frame'
        to_frame_rel = 'tag_0'

        try:
            cop_to_tag_t = self.tf_buffer.lookup_transform(
                to_frame_rel,
                from_frame_rel,
                rclpy.time.Time())
        except TransformException as ex:
            self.get_logger().info(
                f'Could not transform {to_frame_rel} to {from_frame_rel}: {ex}')
            return

            
        t = cop_to_tag_t.transform.translation
        r = cop_to_tag_t.transform.rotation

        cop_to_tag = concatenate_matrices(
            translation_matrix([t.x, t.y, t.z]),
            quaternion_matrix([r.x, r.y, r.z, r.w]),
        )
        """

        # At time 1796599811.994049316
        # - Translation: [-0.248, 0.292, 1.510]
        # - Rotation: in Quaternion (xyzw) [-0.980, -0.001, 0.197, -0.034]
        # - Rotation: in RPY (radian) [3.070, 0.397, -0.012]
        # - Rotation: in RPY (degree) [175.904, 22.753, -0.684]
        # - Matrix:
        # 0.922  0.016 -0.387 -0.248
        # -0.011 -0.998 -0.067  0.292
        # -0.387  0.066 -0.920  1.510
        # 0.000  0.000  0.000  1.000
        

        cop_to_tag = np.array([
            [0.922,0.016,-0.387,-0.248],
            [-0.011,-0.998,-0.067,0.292],
            [-0.387,0.066,-0.920,1.510],
            [0.0,0.0,0.0,1.0],
        ])

        # Tot
        # cop_to_tag = concatenate_matrices(                     
        #     translation_matrix(self.tag_transform),
        #     quaternion_matrix(self.tag_rotation),
        # )

        # link -> optical-> tag
        cl_to_tag = concatenate_matrices(
                    cl_cop,
                    cop_to_tag,
                )

        #base -> tag -> inv link->tag
        base_to_camera = concatenate_matrices(
            base_to_tag,
            inverse_matrix(cl_to_tag),
        )

        translation = translation_from_matrix(base_to_camera)
        rotation = quaternion_from_matrix(base_to_camera)
        
        t = self.create_transform(translation, rotation)
        self.tf_static_broadcaster.sendTransform(t)
    
        self.get_logger().info(f'Translation: {translation}', once=True)
        self.get_logger().info(f'rotation: {rotation}', once=True)

    def create_transform(self, translation, rotation):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base'
        t.child_frame_id = 'camera_link'
        t.transform.translation.x = translation[0]
        t.transform.translation.y = translation[1]
        t.transform.translation.z = translation[2]
        t.transform.rotation.x = rotation[0]
        t.transform.rotation.y = rotation[1]
        t.transform.rotation.z = rotation[2]
        t.transform.rotation.w = rotation[3]
        return t

    def create_marker(self, p):
        msg_b = Marker()
        msg_b.header.stamp = self.get_clock().now().to_msg()
        msg_b.header.frame_id = 'base'
        msg_b.ns = 'world_projectile'
        msg_b.id = 0
        msg_b.type = Marker.SPHERE
        msg_b.action = Marker.ADD
        msg_b.pose.position = p.point
        msg_b.pose.orientation.w = 1.0
        msg_b.scale.x = 0.05
        msg_b.scale.y = 0.05
        msg_b.scale.z = 0.05
        msg_b.color.r = 1.0
        msg_b.color.g = 0.0
        msg_b.color.b = 0.0
        msg_b.color.a = 1.0
        return msg_b


    # async def projectile_callback(self, msg):
    #     """
    #     Move to detected projectile.

    #     Args:
    #         request (Empty.Request): Empty service request.
    #         response (Empty.Response): Empty service response.

    #     Returns:
    #         Empty.Response: The empty service response.

    #     """
    #     self.get_logger().info(f'Received projectile message: {msg}', throttle_duration_sec=1.0)

    #     try:
    #         p = self.tf_buffer.transform(msg, 'base')  # world -> ball 
    #     except Exception as e:
    #         self.get_logger().warning(f'Transform failed: {e}')
    #         return

    #     # camera -> ball
    #     # proj_pos = (p.point.x,p.point.y,p.point.z)
    #     self.get_logger().info(f'Projectile position: {p}')

    #     msg_b = self.create_marker()
    #     self.point_pub.publish(msg_b)

    #     # TODO Transform projectile pose to world frame using calibration
    #     # TODO Plan robot motion to projectile position
        
    # async def move_pick_node(self):
    #     """Move the arm through the pick sequence."""

    #     # current robot position for the current z position
    #     curr_pose = await self.motion_interface.get_fk()

    #     # Moves the arm directly above the object
    #     x, y, _ = self.target_pos
    #     pose_above_box = Pose()
    #     pose_above_box.position.x = x
    #     pose_above_box.position.y = y
    #     pose_above_box.position.z = curr_pose[-1].pose.position.z

    #     # get current orientation
    #     pose_above_box.orientation = curr_pose[-1].pose.orientation

    #     above_traj = await self.motion_interface.plan(
    #         start=None, goal=pose_above_box, cartesian=True
    #     )
    #     await self.motion_interface.execute(above_traj)
    #     await self.delay(2.0)

    #     # Opens the gripper
    #     await self.motion_interface.open_gripper()
    #     await self.delay(2.0)

    #     # Moves directly downwards until the object is between the grippers
    #     # add the x offset based on box height
    #     # check if this is z
    #     pose_with_box = deepcopy(pose_above_box)
    #     pose_with_box.position.z = 0.18

    #     move_down_traj = await self.motion_interface.plan(
    #         start=None, goal=pose_with_box, cartesian=True
    #     )
    #     await self.motion_interface.execute(move_down_traj)
    #     await self.delay(2.0)

    #     # Closes the grippers
    #     # success = await self.motion_interface.grasp()
    #     await self.delay(2.0)
    #     await self.motion_interface.attach_obj('target')
    #     self.get_logger().info('Target attached')

    #     # Lifts the object slightly off the table
    #     pose_hold_box = deepcopy(pose_with_box)
    #     pose_hold_box.position.z = pose_with_box.position.z + 0.15  # check this value

    #     lift_traj = await self.motion_interface.plan(
    #         start=None, goal=pose_hold_box, cartesian=True
    #     )
    #     await self.motion_interface.execute(lift_traj)
    #     await self.delay(2.0)

    #     # Moves the object to the other side of the obstacle
    #     y_pos = 0.5
    #     pose_end_goal = deepcopy(pose_hold_box)
    #     pose_end_goal.position.y = y_pos

    #     obstacle_plan_traj = await self.motion_interface.plan(
    #         start=None, goal=pose_end_goal, cartesian=False
    #     )
    #     await self.motion_interface.execute(obstacle_plan_traj)
    #     await self.delay(2.0)

    #     # Releases the object and detaches the rectangle
    #     await self.motion_interface.open_gripper()
    #     await self.delay(6.0)
    #     await self.motion_interface.detach_obj('target')

def main(args=None):
    """
    Run the calibration tester node.
    Args:
        args (list[str], optional): Command-line arguments passed to rclpy.
    """
    rclpy.init(args=args)
    node = CalibrationTester()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
