import rclpy
from rclpy.node import Node

from sensor_msgs.msg import CameraInfo, Image
from image_geometry import PinholeCameraModel
from cv_bridge import CvBridge

import numpy as np


class PinHoleCamera(Node):

    def __init__(self):
        super().__init__("pin_hole_camera")

        self.camera_model = PinholeCameraModel()
        self.rgb_recieved = False

        self.bridge = CvBridge()
        self.depth_image = None

        # RGB camera calibration
        self.rgb_sub = self.create_subscription(CameraInfo, "/camera/camera/color/camera_info", self.rgb_callback, 10)

        # Depth aligned to RGB
        self.depth_sub = self.create_subscription(Image, "/camera/camera/aligned_depth_to_color/image_raw", self.depth_callback,10,)

    def rgb_callback(self, img):

        self.camera_model.fromCameraInfo(img)
        self.rgb_recieved = True
        self.get_logger().info("rgb received")

    def depth_callback(self, img):

        self.depth_image = self.bridge.imgmsg_to_cv2(
            img, desired_encoding="passthrough"
        )  # img to numpy array (opencv uses numpy apparently)
        #desired_encoding="passthrough": convert to numpy array while still keeping the pixel encoding

        self.get_logger().info("depth received")

    def pixel_to_3d(self, u, v):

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
            self.get_logger().error("depth convert didnt work")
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


def main(args=None):

    rclpy.init(args=args)

    node = PinHoleCamera()

    try:
        while rclpy.ok():

            rclpy.spin_once(node, timeout_sec=0.1)

            # converrt here
            point = node.pixel_to_3d(400, 200)

            if point is not None:
                X, Y, Z = point
                node.get_logger().info(f"Camera XYZ: X={X:.3f}, Y={Y:.3f}, Z={Z:.3f}")

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
