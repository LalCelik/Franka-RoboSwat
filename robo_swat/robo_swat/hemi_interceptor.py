import math
from rclpy.node import Node
import rclpy
from nav_msgs.msg import Path
from robotcontrol.motion_planning_interface import MotionPlanningInterface
from geometry_msgs.msg import TransformStamped, Pose
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
import numpy as np
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point

from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

class Interceptor(Node):
    def __init__(self):
        super().__init__('interceptor')

        self.callback_group = MutuallyExclusiveCallbackGroup()
        self.traj_sub = self.create_subscription(Path, '/ball_trajectory/wls_path', self.traj_callback, 10, callback_group=self.callback_group)
        # Hemisphere geometry in robot base frame
        self.declare_parameter('hemisphere_center', [0.6, 0.0, 0.4])
        self.declare_parameter('hemisphere_radius', 0.35)

        # Direction the hemisphere's curved half faces
        self.declare_parameter('hemisphere_forward', [1.0, 0.0, 0.0])

        self.hemisphere_center = np.array(
            self.get_parameter('hemisphere_center').value,
            dtype=float
        )

        self.hemisphere_radius = float(
            self.get_parameter('hemisphere_radius').value
        )

        self.hemisphere_forward = np.array(
            self.get_parameter('hemisphere_forward').value,
            dtype=float
        )

        self.hemisphere_forward /= np.linalg.norm(self.hemisphere_forward)
        self.goal = None
        self.motion_interface = MotionPlanningInterface(self)
        self.tf_static_broadcaster = StaticTransformBroadcaster(self)

        # TODO: have a parameter that calls a config file of the camera_link
        self.declare_parameter('camera_link_position', [1.132, 0.811, 0.325]) # add defaults
        self.camera_link_position = self.get_parameter('camera_link_position').value

        self.declare_parameter('camera_link_orientation', [0.330, 0.618, -0.629, -0.338]) # add defaults
        self.camera_link_orientation = self.get_parameter('camera_link_orientation').value
        self.base_to_camera()
        self.is_scene_loaded = False
        self.startup_timer = self.create_timer(1.0, self.startup, callback_group=self.callback_group)

        self.hemisphere_pub = self.create_publisher(
            Marker,
            '/interceptor/hemisphere',
            10
        )

        self.publish_hemisphere()

    async def startup(self):
        '''Runs once, one second after the node starts'''
        self.startup_timer.cancel()
        await self.motion_interface.scene.load_scene()
        self.is_scene_loaded = True
        self.get_logger().info('Scene loaded')

    def base_to_camera(self):
        """Broadcast a static transform from the base to the camera_link"""
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base'
        t.child_frame_id = 'camera_link'
        t.transform.translation.x = float(self.camera_link_position[0])
        t.transform.translation.y = float(self.camera_link_position[1])
        t.transform.translation.z = float(self.camera_link_position[2])
        t.transform.rotation.x = float(self.camera_link_orientation[0])
        t.transform.rotation.y = float(self.camera_link_orientation[1])
        t.transform.rotation.z = float(self.camera_link_orientation[2])
        t.transform.rotation.w = float(self.camera_link_orientation[3])
        self.tf_static_broadcaster.sendTransform(t)

    def find_hemisphere_intersection(self, path):
        """
        Find the first trajectory intersection with the curved surface
        of a hemisphere.

        Returns:
            np.ndarray: Intersection point in base frame, or None.
        """

        center = self.hemisphere_center
        radius = self.hemisphere_radius
        forward = self.hemisphere_forward

        points = [
            np.array([
                pose.pose.position.x,
                pose.pose.position.y,
                pose.pose.position.z
            ], dtype=float)
            for pose in path.poses
        ]

        for i in range(len(points) - 1):
            p0 = points[i]
            p1 = points[i + 1]

            d = p1 - p0
            relative = p0 - center

            # Solve |p0 + t*d - center|^2 = radius^2
            a = np.dot(d, d)
            b = 2.0 * np.dot(relative, d)
            c = np.dot(relative, relative) - radius**2

            if a < 1e-12:
                continue

            discriminant = b**2 - 4.0 * a * c

            if discriminant < 0:
                continue

            sqrt_disc = math.sqrt(discriminant)

            roots = [
                (-b - sqrt_disc) / (2.0 * a),
                (-b + sqrt_disc) / (2.0 * a)
            ]

            for t in sorted(roots):
                if not 0.0 <= t <= 1.0:
                    continue

                intersection = p0 + t * d

                # Keep only the curved half facing forward
                hemisphere_direction = intersection - center

                if np.dot(hemisphere_direction, forward) < 0:
                    continue

                self.get_logger().info(
                    f"Hemisphere intersection: {intersection}"
                )

                return intersection

        return None

    def quaternion_from_z_axis(self, direction):
        """
        Create a quaternion that aligns the EE local Z axis
        with the given direction.
        """

        direction = np.array(direction, dtype=float)
        direction /= np.linalg.norm(direction)

        z_axis = np.array([0.0, 0.0, 1.0])

        dot = np.dot(z_axis, direction)

        if dot < -0.999999:
            # 180-degree rotation
            return [1.0, 0.0, 0.0, 0.0]

        cross = np.cross(z_axis, direction)

        q = np.array([
            cross[0],
            cross[1],
            cross[2],
            1.0 + dot
        ])

        q /= np.linalg.norm(q)

        return q.tolist()

    async def traj_callback(self, msg):
        if not self.is_scene_loaded:
            self.get_logger().warning('Scene not loaded yet :()')
            return

        self.get_logger().info('Received a path!!!')

        intersection = self.find_hemisphere_intersection(msg)

        if intersection is None:
            self.get_logger().info(
                "Trajectory does not intersect the hemisphere"
            )
            return

        self.goal = Pose()

        self.goal.position.x = float(intersection[0])
        self.goal.position.y = float(intersection[1])
        self.goal.position.z = float(intersection[2])

        # Surface normal points outward from sphere center.
        # EE local Z points inward toward the sphere center.
        inward_normal = self.hemisphere_center - intersection

        q = self.quaternion_from_z_axis(inward_normal)

        self.goal.orientation.x = q[0]
        self.goal.orientation.y = q[1]
        self.goal.orientation.z = q[2]
        self.goal.orientation.w = q[3]

        self.get_logger().info(
            "Found hemisphere collision point. Planning interception!"
        )

        await self.move_to_goal()

    async def move_to_goal(self):
        self.get_logger().info("Planning path!")
        goal_traj = await self.motion_interface.plan(
                    start=None, goal=self.goal, cartesian=True
                )
        self.get_logger().info("Executing trajectory!")
        await self.motion_interface.execute(goal_traj)

    def publish_hemisphere(self):
        marker = Marker()

        marker.header.frame_id = 'base'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'interception_hemisphere'
        marker.id = 0
        marker.type = Marker.TRIANGLE_LIST
        marker.action = Marker.ADD

        marker.pose.position.x = float(self.hemisphere_center[0])
        marker.pose.position.y = float(self.hemisphere_center[1])
        marker.pose.position.z = float(self.hemisphere_center[2])

        marker.pose.orientation.w = 1.0

        marker.scale.x = 1.0
        marker.scale.y = 1.0
        marker.scale.z = 1.0

        marker.color.r = 0.1
        marker.color.g = 0.7
        marker.color.b = 1.0
        marker.color.a = 0.35

        marker.lifetime.sec = 0

        # Hemisphere polar axis
        forward = self.hemisphere_forward

        # Create two perpendicular vectors
        reference = np.array([0.0, 0.0, 1.0])

        if abs(np.dot(forward, reference)) > 0.99:
            reference = np.array([0.0, 1.0, 0.0])

        u = np.cross(forward, reference)
        u /= np.linalg.norm(u)

        v = np.cross(forward, u)
        v /= np.linalg.norm(v)

        radius = self.hemisphere_radius

        phi_steps = 20
        theta_steps = 40

        def vertex(phi, theta):
            direction = (
                np.cos(phi) * forward
                + np.sin(phi) * np.cos(theta) * u
                + np.sin(phi) * np.sin(theta) * v
            )

            return radius * direction

        for i in range(phi_steps):
            phi0 = i * (math.pi / 2) / phi_steps
            phi1 = (i + 1) * (math.pi / 2) / phi_steps

            for j in range(theta_steps):
                theta0 = j * 2 * math.pi / theta_steps
                theta1 = (j + 1) * 2 * math.pi / theta_steps

                p00 = vertex(phi0, theta0)
                p01 = vertex(phi0, theta1)
                p10 = vertex(phi1, theta0)
                p11 = vertex(phi1, theta1)

                # First triangle
                for p in [p00, p10, p11]:
                    marker.points.append(
                        Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
                    )

                # Second triangle
                for p in [p00, p11, p01]:
                    marker.points.append(
                        Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
                    )

        self.hemisphere_pub.publish(marker)
        self.get_logger().info('Published interception hemisphere marker')


def main(args=None):
    """
    Run the picker node.

    Args:
        args (list[str], optional): Command-line arguments passed to rclpy.

    """
    rclpy.init(args=args)
    node = Interceptor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
