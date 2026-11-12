"""
Add, remove, attach, and detach collision objects in the robot's planning scene.

CLIENTS:
  + /apply_planning_scene (ApplyPlanningScene): Service for applying changes to the
    planning scene.

Parameters:
  + scene.objects (string array): Names of the objects loaded by load_scene
  + scene.<name>.size (double array): Box size [x, y, z] of each object, in meters
  + scene.<name>.position (double array): Box center [x, y, z] of each object, in meters

"""

from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject
from moveit_msgs.msg import CollisionObject
from moveit_msgs.msg import PlanningScene as PlanningSceneMsg
from moveit_msgs.msg import PlanningSceneWorld
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive


class PlanningScene:
    """Class for interacting with the robot's planning scene."""

    def __init__(self, node):
        """
        Create the planning scene service client.

        Args:
            node (Node): The ROS2 node used to communicate with the planning scene service.

        """
        self.node = node
        self._applyscene_client = self.node.create_client(
            ApplyPlanningScene, '/apply_planning_scene'
        )

        self.frame = 'base'
        self.collision_objs = {}
        self.scene_objects = self.node.declare_parameter('scene.objects', ['']).value

    async def add_box(self, name, size, pose):
        """
        Add a box to the planning scene.

        Args:
            name (str): Unique name of the object.
            size (list[float]): Box size [x, y, z], in meters.
            pose (Pose): Pose of the center of the box.

        Returns:
            ApplyPlanningScene.Response: The service response.

        """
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
        """
        Remove a box from the planning scene.

        Args:
            name (str): Name of the object to remove.

        Returns:
            Future: Future of the ApplyPlanningScene response.

        """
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
        """
        Attach a box to the robot's end-effector.

        Args:
            name (str): Name of the object to attach.

        Returns:
            ApplyPlanningScene.Response: The service response, or None if the object is unknown.

        """
        if name not in self.collision_objs:
            self.node.get_logger().error(f'Collision object {name} not found')
            return None

        attached_obj = AttachedCollisionObject()
        attached_obj.object.id = name  # AttachCollisionObject
        attached_obj.object.header.frame_id = self.frame

        attached_obj.object = self.collision_objs[name]  # the CollisionObject
        attached_obj.object.operation = CollisionObject.ADD
        attached_obj.link_name = 'fer_hand'
        attached_obj.touch_links = ['fer_leftfinger', 'fer_rightfinger', 'fer_hand']

        scene = PlanningSceneMsg()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(attached_obj)

        request = ApplyPlanningScene.Request()
        request.scene = scene

        future = await self._applyscene_client.call_async(request)
        return future

    async def detach_box(self, name):
        """
        Detach a box from the robot's end-effector.

        Args:
            name (str): Name of the object to detach.

        Returns:
            ApplyPlanningScene.Response: The service response, or None if the object is unknown.

        """
        if name not in self.collision_objs:
            self.node.get_logger().error(f'Collision object {name} not found')
            return None

        dettached_obj = AttachedCollisionObject()
        dettached_obj.object.id = name
        dettached_obj.object.header.frame_id = self.frame
        dettached_obj.object.operation = CollisionObject.REMOVE

        scene = PlanningSceneMsg()
        scene.is_diff = True
        scene.robot_state.is_diff = True

        # do we need to remove from list then add detached box?
        scene.robot_state.attached_collision_objects.append(dettached_obj)

        request = ApplyPlanningScene.Request()
        request.scene = scene

        future = await self._applyscene_client.call_async(request)

        return future

    async def load_scene(self):
        """Add every object listed in the scene.objects parameter to the planning scene."""
        for obj_name in self.scene_objects:
            if not obj_name:
                continue
            size = self.node.declare_parameter(f'scene.{obj_name}.size', [0.1, 0.1, 0.1]).value
            position = self.node.declare_parameter(
                f'scene.{obj_name}.position', [0.0, 0.0, 0.0]
            ).value

            pose = Pose()
            pose.position.x = position[0]
            pose.position.y = position[1]
            pose.position.z = position[2]
            pose.orientation.w = 1.0

            await self.add_box(obj_name, size, pose)
