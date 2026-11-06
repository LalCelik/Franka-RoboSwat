"""
Make the robot pick up an object.

Parameters:
  + 

SERVICES:
  + pick (Empty): Run the object pick-up movement sequence

PUBLISHERS:
  + 

"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Empty
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from sensor_msgs.msg import JointState

from robotcontrol.motion_planner import MotionPlanner

def d2r(deg):
    """Convert degrees to radians."""
    import math
    return deg * math.pi / 180.0

class Picker(Node):

    def __init__(self):
        super().__init__('picker')
        # TODO
        # self.MotionPlanningInterface
        self.callback_group = MutuallyExclusiveCallbackGroup()
        self.pick_srv = self.create_service(Empty, "pick", self.pick_callback, callback_group = self.callback_group)

        self.motion_planner = MotionPlanner(self)
        self.num_joints = 7    # TODO: Get dynamically

    def pick_callback(self, request, response):
        # pick up object
        goal_config = JointState()
        goal_config.header.stamp = self.get_clock().now().to_msg()
        goal_config.name = ["fer_joint1", "fer_joint2", "fer_joint3", "fer_joint4", "fer_joint5", "fer_joint6", "fer_joint7"]
        goal_config.position = [d2r(119), d2r(51), d2r(-112), d2r(-110), d2r(59), d2r(84), d2r(160) ]

        self.motion_planner.plan_config_to_config_path(goal_config)
        return response

def main(args=None):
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