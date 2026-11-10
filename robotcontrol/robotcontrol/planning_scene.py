# import rclpy
# from rclpy.node import Node
# from std_srvs.srv import Empty
# from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive
from moveit_msgs.srv import ApplyPlanningScene
from moveit_msgs.msg import PlanningScene as PlanningSceneMsg
from moveit_msgs.msg import PlanningSceneWorld
from moveit_msgs.msg import AttachedCollisionObject
from geometry_msgs.msg import Pose

"""
SERVICE
/GetPlanningScene
    PlanningSceneComponents components
    ---
    PlanningScene scene

/apply_planning_scene 
--------------------------------------------------------
MSG:
***/PlanningSceneComponents***

***moveit_msgs/PlanningSceneWorld.msg*** 
    CollisionObject[] collision_objects

***moveit_msgs/PlanningScene.msg ***


***moveit_msgs/CollisionObject.msg***
    byte ADD=0 # add object
    byte REMOVE=1 #remove object
    byte APPEND=2 # append if exist, add if not exist

CollisionObject

GraspPlanning.srv
    target CollisionObject (object to be grasped)
    list of Graps[]
Grasp.msg

ApplyPlanningScene

RobotState takes attached collision objects
pick_node actually moves

scene.world.collision_objects has the list of collision objects that we added (using the .ADD)
"""


class PlanningScene:
    """Controls plan for scene"""

    # TODO callbackgroup
    # TODO aysnc -> funcs

    def __init__(self, node):
        self.node = node
        # self._collision_pub = self.node.create_publisher(CollisionObject, '/collision_object', 10)
        self._applyscene_client = self.node.create_client(
            ApplyPlanningScene, "/apply_planning_scene"
        )

        self.frame = "base"
        self.collision_objs = {}
        self.scene_objects = self.node.declare_parameter('scene.objects', ['']).value

    async def add_box(self, name, size, pose):  # add object
        obj = CollisionObject()
        prim = SolidPrimitive()
        obj.id = name
        obj.header.frame_id = self.frame
        obj.operation = CollisionObject.ADD
        prim.type = SolidPrimitive().BOX
        prim.dimensions = size
        obj.primitive_poses.append(pose)
        obj.primitives.append(prim)

        sceneWorld = PlanningSceneWorld()
        sceneWorld.collision_objects.append(obj)

        scene = PlanningSceneMsg()
        scene.is_diff = True  # to make it different from other scene
        scene.world.collision_objects.append(obj)

        request = ApplyPlanningScene.Request()
        request.scene = scene

        future = await self._applyscene_client.call_async(request)

        self.collision_objs[name] = obj

        return future

    def remove_box(self, name):
        obj = CollisionObject()
        obj.id = name
        obj.header.frame_id = self.frame
        obj.operation = CollisionObject.REMOVE

        scene = PlanningSceneMsg()
        scene.is_diff = True
        scene.world.collision_objects.append(obj)

        request = ApplyPlanningScene.Request()
        request.scene = scene

        self.collision_objs.pop(name, None)
        future = self._applyscene_client.call_async(request)

        return future

    async def attach_box(self, name):

        if name not in self.collision_objs:
            self.node.get_logger().error(f"Collision object {name} not found")
            return None

        attached_obj = AttachedCollisionObject()
        attached_obj.object.id = name  # AttachCollisionObject
        attached_obj.object.header.frame_id = self.frame

        attached_obj.object = self.collision_objs[name]  # the CollisionObject
        attached_obj.object.operation = CollisionObject.ADD
        attached_obj.link_name = "fer_hand"
        attached_obj.touch_links = ["fer_leftfinger", "fer_rightfinger", "fer_hand"]

        scene = PlanningSceneMsg()
        scene.is_diff = True
        scene.robot_state.attached_collision_objects.append(attached_obj)

        request = ApplyPlanningScene.Request()
        request.scene = scene

        future = await self._applyscene_client.call_async(request)
        return future

    async def detach_box(self, name):
        if name not in self.collision_objs:
            self.node.get_logger().error(f"Collision object {name} not found")
            return None

        dettached_obj = AttachedCollisionObject()
        dettached_obj.object.id = name
        dettached_obj.object.header.frame_id = self.frame
        dettached_obj.object.operation = CollisionObject.REMOVE

        scene = PlanningSceneMsg()
        scene.is_diff = True
        scene.robot_state.is_diff = True

        #do we need to remove from list then add detached box?
        scene.robot_state.attached_collision_objects.append(dettached_obj)

        request = ApplyPlanningScene.Request()
        request.scene = scene

        future = await self._applyscene_client.call_async(request)

        return future

    # def check_scene_update(
    #     self, future
    # ):  # check if scene is updated for add and remove box
    #     response = future.result()

    #     if response.success:
    #         self.node.get_logger().info("Planning scene updated!")
    #     else:
    #         self.node.get_logger().error("Planning scene update failed!")

    async def load_scene(self):
        for obj_name in self.scene_objects:
            if not obj_name: 
                continue
            # if not self.node.has_parameter(f'scene.{obj_name}.size') and self.node.has_parameter(f'scene.{obj_name}.position'):
            #     size = self.node.declare_parameter(f'scene.{obj_name}.size', [0.1, 0.1, 0.1]).value
            #     position = self.node.declare_parameter(f'scene.{obj_name}.position', [0.0, 0.0, 0.0]).value

            size = self.node.declare_parameter(f'scene.{obj_name}.size', [0.1, 0.1, 0.1]).value
            position = self.node.declare_parameter(f'scene.{obj_name}.position', [0.0, 0.0, 0.0]).value

            pose = Pose()
            pose.position.x = position[0]
            pose.position.y = position[1]
            pose.position.z = position[2]
            pose.orientation.w = 1.0

            await self.add_box(obj_name, size, pose)

