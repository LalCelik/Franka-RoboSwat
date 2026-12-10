"""
Calibration tester node

Note: You need to run calibration after every time you build. It installs to the share directory, which is overwritten
      on each colcon build. TODO: Fix this? One option could be to remove the one in src/ and just use the 
      installed version? Hmm...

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
import os
import yaml
from ament_index_python.packages import get_package_share_directory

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

        self.declare_parameter('output_yaml',os.path.join(get_package_share_directory('robo_swat'),'config','camera_link_params.yaml'))

        self.tf_static_broadcaster = StaticTransformBroadcaster(self)
        # self.create_base_to_camera()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer,self)
        # self.calib_timer = self.create_timer(0.5,self.create_base_to_camera)

        # TODO: Solve for world to camera transform based on loaded calibration and known transform to tag from world 

        self.num_samples = 10
        self.cam_translations = []
        self.cam_rotations = []
        self.last_stamp = None
        self.calib_timer = self.create_timer(0.1, self.create_base_to_camera)
        

    def save_yaml(self,translation,rotation):
        """Write the camera pose where the interceptor loads it from."""
        data = {'/**':{'ros__parameters':{
            'camera_link_position':[float(v) for v in translation],
            'camera_link_orientation':[float(v) for v in rotation],
        }}}
        with open(self.get_parameter('output_yaml').value,'w') as f:
            yaml.safe_dump(data,f,default_flow_style=None,sort_keys=False)

    def create_base_to_camera(self):
        base_to_tag = np.array([
            [0.0,  0.0, 1.0,  0.076],
            [1.0,  0.0,  0.0,  0.0],
            [0.0, 1.0,  0.0, 0.0675],
            [0.0,  0.0,  0.0,  1.0],
        ])

        try:
            tf_stamped = self.tf_buffer.lookup_transform('camera_link','tag_0',rclpy.time.Time())
        except TransformException as ex:
            self.get_logger().info(f'Waiting for tag_0: {ex}',throttle_duration_sec=2.0)
            return

        stamp = (tf_stamped.header.stamp.sec, tf_stamped.header.stamp.nanosec)
        if stamp == self.last_stamp:
            return
        self.last_stamp = stamp

        # link -> tag, straight from TF (already includes link -> optical)
        tf = tf_stamped.transform
        cl_to_tag = concatenate_matrices(
            translation_matrix([tf.translation.x,tf.translation.y,tf.translation.z]),
            quaternion_matrix([tf.rotation.x,tf.rotation.y,tf.rotation.z,tf.rotation.w]),
        )

        #base -> tag -> inv link->tag
        base_to_camera = concatenate_matrices(
            base_to_tag,
            inverse_matrix(cl_to_tag),
        )

        self.cam_translations.append(translation_from_matrix(base_to_camera))
        self.cam_rotations.append(quaternion_from_matrix(base_to_camera))
        self.get_logger().info(f'Collected {len(self.cam_translations)}/{self.num_samples} base->camera samples')

        if len(self.cam_translations) < self.num_samples:
            return  

        avg_translation = np.mean(self.cam_translations, axis=0)

        Q = np.array(self.cam_rotations)  # shape (10, 4)
        _, eigvecs = np.linalg.eigh(Q.T @ Q)
        avg_rotation = eigvecs[:, -1]

        t = self.create_transform(avg_translation, avg_rotation)
        self.tf_static_broadcaster.sendTransform(t)
        self.save_yaml(avg_translation, avg_rotation)
        self.calib_timer.cancel()

        # translation = translation_from_matrix(base_to_camera)
        # rotation = quaternion_from_matrix(base_to_camera)

        self.get_logger().info(f'Translation (avg of {self.num_samples}): {avg_translation}')
        self.get_logger().info(f'Rotation (avg of {self.num_samples}): {avg_rotation}')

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
