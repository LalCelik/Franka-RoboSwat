"""
Make the robot pick up an object.

Parameters:
  +

SERVICES:
  + pick (Empty): Run the object pick-up movement sequence

PUBLISHERS:
  +

"""
from geometry_msgs.msg import Point, Quaternion, Pose
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Empty
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from sensor_msgs.msg import JointState

# from robotcontrol.motion_planner import MotionPlanner
# from robotcontrol.planning_scene import PlanningScene
# from robotcontrol.robot_state import RobotState

from robotcontrol.motion_planning_interface import MotionPlanningInterface

def d2r(deg):
    """Convert degrees to radians."""
    import math
    return deg * math.pi / 180.0

class Picker(Node):

    def __init__(self):
        super().__init__("picker")
        # TODO
        # self.MotionPlanningInterface
        self.callback_group = MutuallyExclusiveCallbackGroup()
        self.pick_srv = self.create_service(Empty, "pick", self.pick_callback, callback_group = self.callback_group)

        self.motion_interface = MotionPlanningInterface(self)
        # self.robot_state = RobotState(self)
        # self.motion_planner = MotionPlanner(self, self.robot_state)
        # self.planningscene = PlanningScene(self)

        #this
        # self.joint_names = ["fer_joint1", "fer_joint2", "fer_joint3", "fer_joint4", "fer_joint5", "fer_joint6", "fer_joint7"]
        # self.link_names = ["fer_link0", "fer_link1", "fer_link2", "fer_link3", "fer_link4", "fer_link5", "fer_link6", "fer_link7", "fer_link8"]

        self.num_joints = 7    # TODO: Get dynamically

    async def pick_callback(self, request, response):
        # pick up object
        # goal_config = JointState()
        # goal_config.header.stamp = self.get_clock().now().to_msg()
        # goal_config.name = self.joint_names
        # goal_config.position = [d2r(119), d2r(51), d2r(-112), d2r(-110), d2r(59), d2r(84), d2r(160) ]
        # plan = await self.motion_planner.plan_config_to_config_path(goal_config)
        # future = await self.motion_planner.execute_trajectory(plan)

        #Load the scene defined in yaml
        # await self.motion_interface.scene.load_scene()
        # self.get_logger().info("loaded scene")

        position = Point()
        position.x = 0.6
        position.y = 0.0
        position.z = 0.5
        orientation = Quaternion()
        self.get_logger().info(f'Position: {position}')
        self.get_logger().info(f'Quarternion: {orientation}')
        plan_1 = await self.motion_interface.planner.plan_to_pose_path(position=position, orientation=orientation)
        future_1 = await self.motion_interface.planner.execute_trajectory(plan_1)

        # start = Pose()
        # start.position = Point()
        # start.position.x = 0.6
        # start.position.y = 0.0
        # start.position.z = 0.5
        # start.orientation = Quaternion()
        # start.orientation.x = 0.0
        # start.orientation.y = 0.0
        # start.orientation.z = 0.0
        # start.orientation.w = 1.0

        # goal = Pose()
        # goal.position = Point()
        # goal.position.x = 0.0
        # goal.position.y = 0.6
        # goal.position.z = 0.4
        # goal.orientation = Quaternion()
        # goal.orientation.x = 0.0
        # goal.orientation.y = 0.0
        # goal.orientation.z = 0.0
        # goal.orientation.w = 1.0
        # plan_2 = await self.motion_planner.plan_cartesian_path(start, goal)
        # future_2 = await self.motion_planner.execute_trajectory(plan_2)
        # pose1 = Pose()
        # pose1.position.x = 0.5
        # pose1.position.y = 0.0
        # pose1.position.z = 0.5
        # pose1.orientation.x = 0.0
        # pose1.orientation.y = 0.0
        # pose1.orientation.z = 0.0
        # pose1.orientation.w = 1.0

        # pose2 = Pose()
        # pose2.position.x = -0.5
        # pose2.position.y = 0.0
        # pose2.position.z = -0.5
        # pose2.orientation.x = 0.0
        # pose2.orientation.y = 0.0
        # pose2.orientation.z = 0.0
        # pose2.orientation.w = 1.0

        # planning_sceneADD = await self.motion_interface.scene.add_box("box", [0.1, 0.1, 0.1], pose1)
        # await self.motion_interface.scene.add_box("box1", [0.1, 0.1, 0.1], pose2)

        # attach_box = await self.motion_interface.scene.attach_box("box")
        # await self.motion_interface.scene.attach_box("box1")

        # detach_box = await self.motion_interface.scene.detach_box("box")
        # self.get_logger().info(f"detach_box: {detach_box}")

        #load the scene from the yaml
        # await self.motion_interface.scene.load_scene()
        # self.get_logger().info("loaded scene")

        await self.motion_interface.open_gripper()
        self.get_logger().info("gripper open")
        return response

# def move_pick_node(self):
#     # Moves the arm directly above the object
#     self.motion_planning_interface.plan(self, start=None, goal=None, cartesian=False)

#     # Opens the gripper
#     self.motion_planning_interface.open_gripper(position=None, orientation=None, start_config=None)

#     # Moves directly downwards until the object is between the grippers
#     # add the x offset based on box height
#     self.motion_planning_interface.plan(start=None, goal=None, cartesian=False)

#     # Closes the grippers
#     self.motion_planning_interface.close_gripper(position=None, orientation=None, start_config=None)

#     # Lifts the object slightly off the table
#     self.motion_planning_interface.plan(start=None, goal=None, cartesian=False)

#     # Attaches a rectangle (roughly corresponding to the size of the object) to the end-effector
#     self.motion_planning_interface.attach_obj(obj_name)

#     # Moves the object to the other side of the obstacle
#     #load obstacle position value
#     #plan to go behind it
#     self.motion_planning_interface.plan(start=None, goal=None, cartesian=False)

#     # Releases the object and detaches the rectangle
#     self.motion_planning_interface.open_gripper(position=None, orientation=None, start_config=None)
#     self.motion_planning_interface.detach_obj(obj_name)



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


if __name__ == "__main__":
    main()
