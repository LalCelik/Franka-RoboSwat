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

        # # Load the scene defined in yaml
        # await self.motion_interface.scene.load_scene()
        # self.get_logger().info("loaded scene")

        # move_on_top_path = await self.motion_interface.plan(start = None, goal = self.target_pos)
        

        # position = Point()
        # position.x = 0.6
        # position.y = 0.0
        # position.z = 0.5
        # orientation = Quaternion()
        # self.get_logger().info(f'Position: {position}')
        # self.get_logger().info(f'Quarternion: {orientation}')
        # plan_1 = await self.motion_interface.planner.plan_to_pose_path(position=position, orientation=orientation)
        # future_1 = await self.motion_interface.planner.execute_trajectory(plan_1)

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
        await self.motion_interface.scene.load_scene()
        self.get_logger().info("loaded scene")

        await self.move_pick_node()

        await self.motion_interface.open_gripper()
        self.get_logger().info("gripper open")
        return response

    async def move_pick_node(self):

        # await self.motion_interface.scene.load_scene()
        self.target_size = self.get_parameter('scene.target.size').value
        self.target_pos = self.get_parameter('scene.target.position').value

        self.obstacle_size = self.get_parameter('scene.obstacle.size').value
        self.obstacle_pos = self.get_parameter('scene.obstacle.position').value

        #current robot position for the current z position
        curr_pose = await self.motion_interface.get_fk()

        # Moves the arm directly above the object
        x,y,z = self.target_pos
        pose_above_box = Pose()
        pose_above_box.position.x = x
        pose_above_box.position.y = y
        pose_above_box.position.z =  curr_pose[0].pose.position.z

        above_traj = await self.motion_interface.plan(start=None, goal=None, cartesian=pose_above_box)
        await self.motion_interface.execute(above_traj)

        # Opens the gripper
        open_grip_traj = await self.motion_interface.open_gripper()
        await self.motion_interface.execute(open_grip_traj)

        # Moves directly downwards until the object is between the grippers
        # add the x offset based on box height
        #check if this is z
        pose_with_box = pose_above_box
        pose_with_box.z = self.target_size[2]
        
        move_down_traj = await self.motion_interface.plan(start=None, goal=None, cartesian=pose_with_box)
        await self.motion_interface.execute(move_down_traj)

        # Closes the grippers
        close_grip_traj = await self.motion_interface.close_gripper()
        await self.motion_interface.execute(close_grip_traj)

        # Lifts the object slightly off the table
        pose_hold_box = pose_with_box
        pose_hold_box.z = pose_with_box.z + 0.6 #check this value
        
        lift_traj = await self.motion_interface.plan(start=None, goal=None, cartesian=pose_hold_box)
        await self.motion_interface.execute(lift_traj)

        # Attaches a rectangle (roughly corresponding to the size of the object) to the end-effector
        await self.motion_interface.attach_obj("target")

        # Moves the object to the other side of the obstacle
        #load obstacle position value
        #plan to go behind it
        x_pos = self.obstacle_pos.x + self.obstacle_size.x/2 + 0.2
        pose_end_goal = pose_hold_box
        pose_end_goal.x = x_pos

        obstacle_plan_traj = await self.motion_interface.plan(start=None, goal=None, cartesian=pose_end_goal)
        await self.motion_interface.execute(obstacle_plan_traj)

        # Releases the object and detaches the rectangle
        release_traj = await self.motion_interface.open_gripper()
        await self.motion_interface.execute(release_traj)

        detach_traj = await self.motion_interface.detach_obj("target")
        await self.motion_interface.execute(detach_traj)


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
