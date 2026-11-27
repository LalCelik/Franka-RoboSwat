"""Detect the ball in the RGB image and publish its position."""

import sys

import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image

from robo_swat.robo_swat.detector import Detector


class DetectorNode(Node):
    """Subscribe to the camera image and publish the ball's position."""

    def __init__(self):
        """Initialize the node, publishers, subscriber, and detector."""
        super().__init__('projectile_detector')
        self.bridge = CvBridge()
        self.frame = None
        self.detector = Detector()

        # /camera/rgb/image_raw
        # raw image with RGB
        self.create_subscription(Image,'/camera/rgb/image_raw', self.convert_image,10)
        self._image = self.create_publisher(Image,'/projectile/image',10)
        self._point = self.create_publisher(Point,'/projectile/points',10)
        self.counter = 0

    def convert_image(self, msg):
        self.frame = self.bridge.imgmsg_to_cv2(msg,'bgr8')
        result_img, center = self.detector.process(self.frame)

        #turn cv image into a msg
        #img has the detection result on it (the mask)
        image_message = self.bridge.cv2_to_imgmsg(result_img,'bgr8')
        image_message.header = msg.header
        self._image.publish(image_message)

        #x,y,z (z is a placeholder until depth)
        x,y,z = center
        if center is not None:
            self._point.publish(Point(float(x), float(y), 0.0))


def main(args=None):
    """Initialize and run the detector node."""
    try:
        with rclpy.init(args=args):
            node = DetectorNode()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)