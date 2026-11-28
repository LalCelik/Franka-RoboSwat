import rclpy
from rclpy.node import Node

from sensor_msgs.msg import CameraInfo, Image
from image_geometry import PinholeCameraModel
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from robo_swat.detector import Detector
import cv2
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

import numpy as np


class PinDetector(Node):
    def __init__(self):
        super().__init__("pin_hole_camera")

        self.camera_model = PinholeCameraModel()
        self.rgb_recieved = False

        self.bridge = CvBridge()
        self.depth_image = None

        self.cam_info_sub = self.create_subscription(CameraInfo, "/camera/camera/color/camera_info", self.info_callback, 10)
        
        self.create_subscription(Image,'/camera/camera/color/image_raw',self.rgb_callback,10)
        self.depth_sub = self.create_subscription(Image, "/camera/camera/aligned_depth_to_color/image_raw", self.depth_callback,10,)
        self.header = None
        self.tf_broadcaster = TransformBroadcaster(self)

        self._image = self.create_publisher(Image,'/projectile/image',10)
        self._point = self.create_publisher(Point,'/projectile/points',10)
        self.counter = 0
        self.rgb = None
        self.detector = Detector()

    def info_callback(self, img):
        '''Recieve the camera information'''
        self.camera_model.fromCameraInfo(img)
        self.rgb_recieved = True
        # self.get_logger().info("rgb received")

    def rgb_callback(self, msg):
        '''The color image'''
        self.rgb = self.bridge.imgmsg_to_cv2(msg,'bgr8')
        self.header = msg.header

    def depth_callback(self, msg):
        '''The ligned depth image'''
        # img to numpy array (opencv uses numpy apparently)
        # desired_encoding="passthrough": convert to numpy array while still keeping the pixel encoding
        self.depth_image = self.bridge.imgmsg_to_cv2(msg,'passthrough')
        # self.get_logger().info("depth received")

    def pixel_to_3d(self, u, v):

        if self.depth_image is None or not self.rgb_recieved:
            return None
        
        # check img size
        height, width = self.depth_image.shape[:2]
        if not (0 <= u < width and 0 <= v < height):
            return None

        # depth at pixel (u, v)
        depth = self.depth_image[v, u]

        #TODO to meters. not sure what type of data realsense sends so convert both. can check later
        if self.depth_image.dtype == np.uint16:
            depth = float(depth) * 0.001
        elif self.depth_image.dtype == np.float32:
            depth = float(depth)
        else:
            # self.get_logger().error("depth convert didnt work")
            return None

        # check invalid depth
        if not np.isfinite(depth) or depth <= 0:
            return None

        # pixel to 3d
        ray = self.camera_model.projectPixelTo3dRay((u, v))

        X = ray[0] * depth
        Y = ray[1] * depth
        Z = depth

        return X, Y, Z

    def convert_image(self):
        result_img, center = self.detector.process(self.rgb)

        #turn cv image into a msg
        #img has the detection result on it (the mask)
        # image_message = self.bridge.cv2_to_imgmsg(result_img,'bgr8')
        # image_message.header = self.header
        # self._image.publish(image_message)

        #to view
        combined = np.hstack((self.rgb, result_img))
        cv2.imshow('mask',combined)
        cv2.waitKey(1)

        image_message = self.bridge.cv2_to_imgmsg(combined,'bgr8')
        image_message.header = self.header
        self._image.publish(image_message)

        if center is None:
            return

        # convert here
        u, v = center
        point = self.pixel_to_3d(u,v)

        if point is None:
            return 
        
        x, y, z = point

        self.ball_tf(x,y,z)
        self.get_logger().info(f"Camera XYZ: X={x:.3f}, Y={y:.3f}, Z={z:.3f}")
        self._point.publish(Point(x=float(x), y=float(y), z=float(z)))

    def ball_tf(self,x,y,z):
        t = TransformStamped()
        t.header = self.header
        t.child_frame_id = 'ball'
        t.transform.translation.x = float(x)
        t.transform.translation.y = float(y)
        t.transform.translation.z = float(z)
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)


def main(args=None):

    rclpy.init(args=args)

    node = PinDetector()

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

            if node.rgb is not None:
                node.convert_image()
                node.rgb = None

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
