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
from rclpt.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Empty
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup


class Picker(Node):

    def __init__(self):
        super().__init__('picker')
        # TODO
        # self.MotionPlanningInterface
        self.callback_group = MutuallyExclusiveCallbackGroup()
        self.pick_srv = self.create_service(Empty, "pick", self.pick_callback, callback_group = self.callback_group)
        
    

    def pick_callback():
        # pick up object
        raise NotImplementedError("Not implemented fool")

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