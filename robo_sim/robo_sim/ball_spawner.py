"""
Enable a user to spawn projectiles in Gazebo

Parameters:
  + name (string): Name of the projectile
  + position (list of float): Initial position [x, y, z] of the projectile
  + force (float): Magnitude of the force applied to the projectile

SERVICES:
  + spawn_ball (Empty): Spawn a projectile in Gazebo

CLIENTS:
  + /world/swat/create (SpawnEntity): Service to spawn an entity in Gazebo

PUBLISHERS:
  + /world/swat/wrench (EntityWrench): Publish wrench applied to the projectile
  + /cv_pose (PoseStamped): Publish simulated computer vision detections of unlabeled projectiles

"""
import os
import importlib
import random

from gz.transport import Node as GzNode
from gz.msgs.pose_v_pb2 import Pose_V

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import ReentrantCallbackGroup
import rclpy
from rclpy.node import Node
from rclpy.task import Future
from ros_gz_interfaces.srv import SpawnEntity
from ros_gz_interfaces.msg import EntityWrench, Entity
from std_srvs.srv import Empty
from tf2_msgs.msg import TFMessage

# def _import_gz():
#     """Find the installed gz-transport / gz-msgs Python bindings.

#     The module names carry version numbers that depend on the Gazebo release,
#     so try a range of them and use the first pair that imports.

#     Written by Claude
#     """
#     transport = None
#     for v in range(16, 11, -1):
#         try:
#             transport = importlib.import_module(f'gz.transport{v}')
#             break
#         except ImportError:
#             continue
#     pose_v = None
#     for v in range(13, 8, -1):
#         try:
#             pose_v = importlib.import_module(f'gz.msgs{v}.pose_v_pb2').Pose_V
#             break
#         except ImportError:
#             continue
#     if transport is None or pose_v is None:
#         raise ImportError(
#             'Could not import gz-transport / gz-msgs Python bindings. '
#             'Install the matching python3-gz-transport* and python3-gz-msgs* packages.')
#     return transport.Node, pose_v


# GzNode, Pose_V = _import_gz()

class Spawner(Node):
    def __init__(self):
        super().__init__("ball_spawner")

        self.declare_parameter('cv_noise', 0.01)    # std of noise for CV estimates in meters
        self.cv_noise = self.get_parameter('cv_noise').value
        self.declare_parameter('cv_rate', 30.0)       # CV pub rate
        self.cv_period = 1.0 / self.get_parameter('cv_rate').value
        self.declare_parameter('position', [2.0, 1.0, 1.0])
        self.position = self.get_parameter('position').get_parameter_value().double_array_value
        self.declare_parameter('force', 5.0)
        self.force = self.get_parameter('force').get_parameter_value().double_value

        self.cb_group = ReentrantCallbackGroup()

        self.cli = self.create_client(SpawnEntity, f"/world/swat/create", callback_group=self.cb_group)
        self.wrench_pub = self.create_publisher(EntityWrench, f"/world/swat/wrench", 10)

        self.create_service(Empty, '/spawn_ball', self.spawn, callback_group=self.cb_group)

        self.ball_sdf = os.path.join(
            get_package_share_directory('robo_sim'),
            'models',
            'ball',
            'model.sdf',
        )
        self.num_spawned = 0

        self.pending = {}
        self.last_cv_time = None

        self.cv_pub = self.create_publisher(PoseStamped, '/cv_pose', 10)    # TODO: Change to TFMessage so balls can be distinguished by frame id?

        # Node from Gazebo transport package, not same as ros2 node
        self.gz_node = GzNode()
        if not self.gz_node.subscribe(Pose_V, '/world/swat/pose/info', self.on_poses):
            self.get_logger().error('Failed to subscribe to /world/swat/pose/info')

    async def spawn(self, request, response):
        """Spawn a projectile in Gazebo and apply an initial wrench."""
        if not self.cli.wait_for_service(timeout_sec=10.0):
            self.get_logger().error('Spawn service unavailable')
            return response

        # Create future to track ball spawn status
        name = f'ball_{self.num_spawned + 1}'
        exists = Future()
        self.pending[name] = exists
        
        req = SpawnEntity.Request()
        req.entity_factory.name = name
        req.entity_factory.sdf_filename = self.ball_sdf
        req.entity_factory.allow_renaming = False
        req.entity_factory.relative_to = 'world'
        req.entity_factory.pose.position.x = self.position[0]
        req.entity_factory.pose.position.y = self.position[1]
        req.entity_factory.pose.position.z = self.position[2]
        req.entity_factory.pose.orientation.w = 1.0

        result = await self.cli.call_async(req)

        if not result.success:
            self.get_logger().error(f"Failed to spawn entity: {result.status_message}")
            return response

        await exists    # Can't apply wrench till ball exists

        msg = EntityWrench()
        msg.entity.name = f'{name}::link'
        msg.entity.type = Entity.LINK
        msg.wrench.force.x = -self.position[0] * self.force
        msg.wrench.force.y = -self.position[1] * self.force
        msg.wrench.force.z = -self.position[2] * self.force
        self.wrench_pub.publish(msg)
        self.num_spawned += 1
        return response

    def on_poses(self, msg):
        """Publish unlabeled ball detections to simulate CV"""
        # Remove ball from pending if it's pose is being published
        if self.pending:
            seen = {p.name for p in msg.pose}
            for name in list(self.pending):
                if name in seen:
                    fut = self.pending.pop(name, None)
                    if fut is not None and not fut.done():
                        fut.set_result(True)    # Resolve the future

        # Simulate camera frame rate
        t_sim = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        if self.last_cv_time is not None and t_sim - self.last_cv_time < self.cv_period:
            return

        stamp = Time(sec=msg.header.stamp.sec, nanosec=msg.header.stamp.nsec)
        published = False
        for p in msg.pose:
            if not p.name.startswith('ball_'):
                continue
            if p.position.z < 0.0:
                continue
                # TODO: Delete ball below 0?

            out = PoseStamped()
            out.header.stamp = stamp
            out.header.frame_id = 'world'
            out.pose.position.x = p.position.x + random.gauss(0.0, self.cv_noise)
            out.pose.position.y = p.position.y + random.gauss(0.0, self.cv_noise)
            out.pose.position.z = p.position.z + random.gauss(0.0, self.cv_noise)
            out.pose.orientation.w = 1.0
            self.cv_pub.publish(out)
            published = True

        if published:
            self.last_cv_time = t_sim


def main(args=None):
    rclpy.init(args=args)
    node = Spawner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()