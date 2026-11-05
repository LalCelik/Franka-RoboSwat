
from .robot_state import RobotState
from .motion_planner import MotionPlanner
from .planning_scene import PlanningScene

class MotionPlannerInterface():

    def __init__(self, node):
        self.node = node
        self.state = RobotState(node)
        self.scene = PlanningScene(node)
        self.planner = MotionPlanner(node)
        pass