import rclpy
from rclpy.node import Node
from std_srvs.srv import Empty
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

"""
Could use:
/apply_planning_scene service or /planning_scene or /collision_object topic

CollisionObject

"""


class PlanningScene():
    """Controls plan for scene"""

    def __init__(self, node):
        self.node = node
        pass
