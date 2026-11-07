import rclpy
from rclpy.node import Node
from std_srvs.srv import Empty
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive
from moveit_msgs.srv import ApplyPlanningScene
from moveit_msgs.msg import PlanningScene, AttachedCollisionObject, Pose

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

class PlanningScene():
    """Controls plan for scene"""

    def __init__(self, node, robot_state):
        self.node = node
        self.robot_state = robot_state
        self._collision_pub = self.node.create_publisher(CollisionObject, '/collision_object', 10)
        self._applyscene = self.node.create_client(ApplyPlanningScene, '/apply_planning_scene', self.applyscene_callback)
        self.frame = 'world'
        self.collision_objs = {}

    def add_box(self, name, size, pose): #add object
        obj = CollisionObject()
        obj.id = name
        obj.header.frame_id = self.frame
        obj.operation = CollisionObject.ADD
        obj.primitives = SolidPrimitive()
        obj.primitives.type = SolidPrimitive().BOX
        obj.primitives.dimensions = size
        obj.primitive_poses.append(pose)
        obj.primitives.append(obj.primitives)

        scene = PlanningScene()
        scene.is_diff = True # to make it different from other scene

        scene.world.collision_objects.append(obj)
        
        request = ApplyPlanningScene.Request()
        request.scene = scene

        future = self.scene_client.call_async(request)

        self.collision_objs[name] = obj

    def remove_box(self, name):
        obj = CollisionObject()
        obj.id = name
        obj.header.frame_id = self.frame
        obj.operation = CollisionObject.REMOVE

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects.append(obj)   

        request = ApplyPlanningScene.Request()
        request.scene = scene

        future = self.scene_client.call_async(request)
        
    def attach_box(self, name):

        attached_obj = AttachedCollisionObject()
        attached_obj.object.id = name #AttachCollisionObject
        attached_obj.header.frame_id = self.frame
        
        attached_obj.object = self.collision_objs[name] #the CollisionObject
        attached_obj.object.operation = CollisionObject.ADD
        attached_obj.link_name = "fer_hand"
        attached_obj.touch_links = ["fer_leftfinger", "fer_rightfinger", "fer_hand"]

        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.attached_collision_objects.append(attached_obj)

        request = ApplyPlanningScene.Request()
        request.scene = scene

        future = self.scene_client.call_async(request)

    def applyscene_callback(self, request, response):
        return self._client.call_async(request)



        

    
