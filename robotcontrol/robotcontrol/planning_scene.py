import rclpy
from rclpy.node import Node
from std_srvs.srv import Empty
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from moveit_msgs.msg import CollisionObject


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

"""

class PlanningScene():
    """Controls plan for scene"""

    def __init__(self, node):
        self.node = node
        self._collision_pub = self.create_publisher(CollisionObject, '/collision_object', 10)

    def collision_obj(self):
        obj = CollisionObject()
        obj.id = "obj"
        obj.operation = 0 #add the collision object 
        self._collision_pub.publish(obj)
    



    
