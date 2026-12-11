from collections import deque
from enum import Enum
import math
import time

from builtin_interfaces.msg import Time
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from geometry_msgs.msg import PointStamped
from geometry_msgs.msg import Pose
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TransformStamped
from image_geometry import PinholeCameraModel
import message_filters
from moveit_msgs.srv import ServoCommandType
from nav_msgs.msg import Path
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from robo_swat.detector import Detector
from robo_swat.trajectory_estimators import WLSTrajectoryEstimator
from robotcontrol.motion_planning_interface import MotionPlanningInterface
from sensor_msgs.msg import Image
import tf2_geometry_msgs  # noqa: F401
from tf2_ros import Buffer
from tf2_ros import TransformBroadcaster
from tf2_ros import TransformListener
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.msg import Marker


class SwatState(Enum):
    """
    SwatState represents the current state of the swatter robot.

    IDLE: The robot is in a wandering state, waiting for an intercept point to
    be received.

    MOVING: The robot is actively moving towards an intercept point.

    RETURNING: The robot is returning to its default position for wandering
    after an interception attempt.
    """

    IDLE = 0
    MOVING = 1
    RETURNING = 2


class Swatter(Node):
    """
    Detect a thrown ball, predict its trajectory, and swat it with a robotic arm.

    Swatter is a ROS2 node that detects a ball in 3D space using RGB and depth
    images, estimates its trajectory, and commands a robotic arm to intercept
    the ball. It uses a helical motion pattern when idle and switches to
    trajectory following when a ball is detected. The node also publishes
    visualization markers for the predicted trajectory and detected points.

    Publishers:
        - /ball_trajectory/wls: Publishes the predicted trajectory using WLS.
        - /ball_trajectory/wls_path: Publishes the predicted trajectory as a
          nav_msgs/Path message.
        - /projectile/world_points: Publishes detected ball points in the world
          frame.
        - /ball_trajectory/wls_points: Publishes detected ball points in the
            world frame as a Marker SPHERE_LIST.
        - /projectile/image: Publishes the processed image with detected ball.
        - /projectile/points: Publishes the detected ball points as PointStamped.
        - /ball_trajectory: Publishes the predicted trajectory as a Marker LINE_STRIP.
        - /projectile/detected_points_marker: Publishes the detected ball points as a
          Marker SPHERE_LIST.
        - /fer_arm_controller/joint_trajectory: Publishes the joint trajectory for the
          robotic arm.
        - /servo_node/pose_target_cmds: Publishes the target pose for the robotic arm in
          servo mode.


    Subscribers:
        - /camera/camera/color/image_raw: Subscribes to the RGB image stream.
        - /camera/camera/aligned_depth_to_color/image_raw: Subscribes to the
          aligned depth image stream.
        - /camera/camera/color/camera_info: Subscribes to the camera info
          topic for intrinsic parameters.
        - /servo_traj: Subscribes to the joint trajectory commands for the
          robotic arm.


    Parameters:
        - camera_link_position: The position of the camera_link frame relative to
            the robot base frame.
        - camera_link_orientation: The orientation of the camera_link frame
            relative to the robot base frame.


    Clients:
        - /servo_node/switch_command_type: Service client to switch the servo
          command type.

    """

    def __init__(self):
        super().__init__('swatter')

        # Camera and perception
        self.camera_model = PinholeCameraModel()
        self.rgb_recieved = False

        self.bridge = CvBridge()
        self.depth_image = None
        self.rgb = None
        self.header = None
        self.detector = Detector()

        rgb_sub = message_filters.Subscriber(self, Image, '/camera/camera/color/image_raw')
        depth_sub = message_filters.Subscriber(
            self, Image, '/camera/camera/aligned_depth_to_color/image_raw'
        )

        # The largest timestep allowed between frames is less than frame period,
        # so frames will be approximately matched
        self.sync = message_filters.ApproximateTimeSynchronizer([rgb_sub, depth_sub], 10, 0.02)
        self.sync.registerCallback(self.sync_callback)

        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.tf_static_broadcaster = StaticTransformBroadcaster(self)

        self.declare_parameter('camera_link_position', [1.132, 0.811, 0.325])  # add defaults
        self.camera_link_position = self.get_parameter('camera_link_position').value

        self.declare_parameter(
            'camera_link_orientation', [0.330, 0.618, -0.629, -0.338]
        )  # add defaults
        self.camera_link_orientation = self.get_parameter('camera_link_orientation').value
        self.base_to_camera()

        # Detection and trajectory estimation
        self.wls = WLSTrajectoryEstimator()
        self.detected_points = []
        self.detected_points = deque(maxlen=40)
        self.detected_pt = []
        self.last_point = None

        self._session_timeout = 2.0
        self.trajectory_published = False
        self._last_detection_time = None
        self.time_debug_arr = []

        # RViz visualization markers for both methods
        self.wls_marker_pub = self.create_publisher(Marker, '/ball_trajectory/wls', 10)

        # Timed trajectory paths for downstream robotcontrol nodes
        self.wls_path_pub = self.create_publisher(Path, '/ball_trajectory/wls_path', 10)
        self.point_pub = self.create_publisher(Marker, '/projectile/world_points', 10)
        self.wls_points_pub = self.create_publisher(Marker, '/ball_trajectory/wls_points', 10)
        self.detected_marker_pub = self.create_publisher(
            Marker, '/projectile/detected_points_marker', 10
        )

        # Nodes from Intercept:
        self.callback_group = MutuallyExclusiveCallbackGroup()

        # Motion and servo state
        self.goal = None
        self.motion_interface = MotionPlanningInterface(self)
        self.ee_quat = [0.926, 0.377, 0.008, 0.010]
        self.is_scene_loaded = False
        self.is_moving = False

        self.state = SwatState.IDLE
        self.servo_ready = False
        self.hold_pose = None  # latched EE pos while waiting for WLS min_frames
        self.helix_t = 0.0  # phase/time parameter for helical IDLE motion
        self.cmd = None
        self.y_plane = 0.0
        self.last_seen = 0.0
        self.min_frames_init_guess = 2

        # Motion and servo interfaces
        # timing error
        self.traj_out = self.create_publisher(
            JointTrajectory, '/fer_arm_controller/joint_trajectory', 10
        )

        self.pose_pub = self.create_publisher(PoseStamped, '/servo_node/pose_target_cmds', 10)
        self.switch_client = self.create_client(
            ServoCommandType, '/servo_node/switch_command_type'
        )

        # Timers
        self.startup_timer = self.create_timer(
            1.0, self.startup, callback_group=self.callback_group
        )
        self.servo_timer = self.create_timer(0.01, self.servo_step)

    async def startup(self):
        """
        Run once, one second after the node starts.

        Loads the scene and switches the servo to POSE mode
        """
        self.startup_timer.cancel()
        await self.motion_interface.scene.load_scene()
        self.is_scene_loaded = True
        self.get_logger().info('Scene loaded')

        while not self.servo_ready:
            if self.switch_client.wait_for_service(timeout_sec=5.0):
                req = ServoCommandType.Request()
                req.command_type = 2  # POSE
                res = await self.switch_client.call_async(req)
                self.servo_ready = bool(res.success)
                self.helix_start = time.perf_counter()
                self.get_logger().info(f'Servo POSE mode active: {self.servo_ready}')
            else:
                self.get_logger().error('/servo_node/switch_command_type service unavailable')

    def base_to_camera(self):
        """Broadcast a static transform from the base to the camera_link during initialization."""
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

    def info_callback(self, img):
        """
        Receive the camera information.

        Args:
            img (CameraInfo): The camera information message containing intrinsic parameters.

        """
        self.camera_model.fromCameraInfo(img)
        self.rgb_recieved = True

    def sync_callback(self, rgb_msg, depth_msg):
        """
        Synchronize a color and a depth image.

        Args:
            rgb_msg (Image): The color image message.
            depth_msg (Image): The aligned depth image message.

        """
        self.depth_callback(depth_msg)  # depth first -> main() triggers on self.rgb
        self.rgb_callback(rgb_msg)

        # If been more than session timeout, a new throw has begun
        current_time = rgb_msg.header.stamp.sec + rgb_msg.header.stamp.nanosec * 1e-9

        self.convert_image(current_time)

    def rgb_callback(self, msg):
        """
        Process the color image.

        Args:
            msg (Image): The color image message.

        """
        self.rgb = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        self.header = msg.header

    def depth_callback(self, msg):
        """
        Process the aligned depth image.

        Args:
            msg (Image): The aligned depth image message.

        """
        # img to numpy array
        # "passthrough": convert to numpy array while still keeping the pixel encoding
        self.depth_image = self.bridge.imgmsg_to_cv2(msg, 'passthrough')

    def convert_image(self, current_time):
        """
        Process the RGB and depth images to detect the ball at the current_time.

        Estimate its 3D position and update the trajectory estimator.

        Args:
            current_time (float): Current time in seconds to timestamp the detected points.

        """
        result_img, center = self.detector.process(self.rgb, self.depth_image)

        # Debug code for detections, maybe it slows down stuff?
        # combined = np.hstack((self.rgb, result_img))
        # cv2.imshow('mask',combined)
        # cv2.waitKey(1)

        # image_message = self.bridge.cv2_to_imgmsg(combined,'bgr8')
        # image_message.header = self.header
        # self._image.publish(image_message)
        #####

        if center is None:
            return

        self.last_seen = self.get_clock().now().nanoseconds * 1e-9

        if self.state == SwatState.IDLE:
            self.state = SwatState.MOVING
            self.hold_pose = None

        # convert here
        u, v = center
        point = self.detector.pixel_to_3d(u, v, self.depth_image, self.camera_model)

        if point is None:
            return

        x, y, z = point

        # the time the last frame was detected
        if (
            self._last_detection_time is not None
            and current_time - self._last_detection_time > self._session_timeout
        ):
            self.trajectory_published = False
            self.wls.reset()

        if (
            self._last_detection_time is not None
            and current_time - self._last_detection_time > self._session_timeout
        ):
            self.trajectory_published = False
            self.hold_pose = None
            self.wls.reset()
        self._last_detection_time = current_time

        self.ball_tf(x, y, z)

        if self.header is not None and (
            self.header.stamp.sec != 0 or self.header.stamp.nanosec != 0
        ):
            t = self.header.stamp.sec + self.header.stamp.nanosec * 1e-9
        else:
            t = self.get_clock().now().nanoseconds * 1e-9

        p = PointStamped()

        pos = (x, y, z)
        src_frame_id = (
            self.header.frame_id if self.header is not None else 'camera_color_optical_frame'
        )
        try:
            p.point = self.to_base(pos, src_frame_id)
        except Exception:
            return
        p.header.stamp = self.get_clock().now().to_msg()

        msg_b = self.create_marker(p)
        self.point_pub.publish(msg_b)

        self.publish_detected_point_markers(p)

        self.detected_pt.append((x, y, z, t))
        p_update = [p.point.x, p.point.y, p.point.z]
        self.wls.update(p_update, t)
        self.wls.fit_plane()
        if not self.trajectory_published and len(self.wls.buffer) > self.wls.min_frames:
            self.get_logger().info('Publishing trajectories yay!')
            self.publish_trajectories()
            self.trajectory_published = True

    def to_base(self, pos, frame_id):
        """Transform a pose into the base frame."""
        ps = PointStamped()
        ps.header.frame_id = frame_id
        ps.point.x, ps.point.y, ps.point.z = float(pos[0]), float(pos[1]), float(pos[2])
        return self.tf_buffer.transform(ps, 'base').point

    def ball_tf(self, x, y, z):
        """Turn a ball position into a transform and publish it."""
        t = TransformStamped()
        t.header = self.header
        t.child_frame_id = 'ball'
        t.transform.translation.x = float(x)
        t.transform.translation.y = float(y)
        t.transform.translation.z = float(z)
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)

    def create_marker(self, p):
        """
        Create a visualization marker for the detected ball point.

        Args:
            p (PointStamped): The detected ball point in the base frame.

        """
        msg_b = Marker()
        msg_b.header.stamp = self.get_clock().now().to_msg()
        msg_b.header.frame_id = 'base'
        msg_b.ns = 'world_projectile'
        msg_b.id = 0
        msg_b.type = Marker.SPHERE
        msg_b.action = Marker.ADD
        msg_b.pose.position = p.point
        msg_b.pose.orientation.w = 1.0
        msg_b.scale.x = 0.05
        msg_b.scale.y = 0.05
        msg_b.scale.z = 0.05
        msg_b.color.r = 1.0
        msg_b.color.g = 1.0
        msg_b.color.b = 1.0
        msg_b.color.a = 1.0
        return msg_b

    def publish_detected_point_markers(self, p):
        """Publish visualization markers for the detected points and the line connecting them."""
        # Store latest detected point
        self.detected_points.append(p.point)

        # Individual points
        points_marker = Marker()
        points_marker.header.frame_id = 'base'
        points_marker.header.stamp = self.get_clock().now().to_msg()
        points_marker.ns = 'detected_points'
        points_marker.id = 0
        points_marker.type = Marker.SPHERE_LIST
        points_marker.action = Marker.ADD

        points_marker.scale.x = 0.03
        points_marker.scale.y = 0.03
        points_marker.scale.z = 0.03

        points_marker.color.r = 1.0
        points_marker.color.g = 0.0
        points_marker.color.b = 0.0
        points_marker.color.a = 1.0

        points_marker.points = list(self.detected_points)

        # Line connecting points
        line_marker = Marker()
        line_marker.header.frame_id = 'base'
        line_marker.header.stamp = self.get_clock().now().to_msg()
        line_marker.ns = 'detected_line'
        line_marker.id = 1
        line_marker.type = Marker.LINE_STRIP
        line_marker.action = Marker.ADD

        line_marker.scale.x = 0.01

        line_marker.color.r = 0.0
        line_marker.color.g = 1.0
        line_marker.color.b = 0.0
        line_marker.color.a = 1.0

        line_marker.points = list(self.detected_points)

        # Publish both
        self.detected_marker_pub.publish(points_marker)
        self.detected_marker_pub.publish(line_marker)

    def _stamp_from_sec(self, t_sec):
        """Convert float seconds to a ROS2 Time message."""
        sec = int(t_sec)
        nanosec = int(round((t_sec - sec) * 1e9))
        if nanosec >= 1_000_000_000:
            sec += 1
            nanosec -= 1_000_000_000
        return Time(sec=sec, nanosec=nanosec)

    def publish_trajectories(self):
        """Roll out and publish WLS trajectory predictions."""
        wls_pred = self.wls.predict(horizon_s=0.80, dt_step=0.005)
        self.time_debug_arr.append(('after prediction', time.perf_counter()))

        path = self._publish_prediction(
            wls_pred,
            self.wls_marker_pub,
            self.wls_path_pub,
            ns='ball_trajectory_wls',
            color_rgba=(1.0, 1.0, 1.0, 1.0),  # white for WLS
        )

        if path is None:
            return

        if self.is_moving:
            self.get_logger().warning('Still moving, ignoring this trajectory')
            return

        self.is_moving = True
        self.servo_timer.cancel()
        self.executor.create_task(self.run_trajectory, path)
        self.servo_timer = self.create_timer(0.01, self.servo_step)

    def _publish_prediction(self, pred, marker_pub, path_pub, ns, color_rgba):
        """Publish a TrajectoryPrediction as both a Marker LINE_STRIP and a nav_msgs/Path."""
        if pred is None:
            return

        out_frame_id = 'base'
        ref_stamp = self._stamp_from_sec(pred.t_ref)

        marker = Marker()
        marker.header.frame_id = out_frame_id
        marker.header.stamp = ref_stamp
        marker.ns = ns
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.015
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color_rgba

        path = Path()
        path.header.frame_id = out_frame_id
        path.header.stamp = ref_stamp

        points_marker = Marker()
        points_marker.header.frame_id = 'base'
        points_marker.header.stamp = ref_stamp
        points_marker.ns = ns + '_points'
        points_marker.id = 1
        points_marker.type = Marker.SPHERE_LIST
        points_marker.action = Marker.ADD

        # Sphere size
        points_marker.scale.x = 0.025
        points_marker.scale.y = 0.025
        points_marker.scale.z = 0.025

        points_marker.color.r = color_rgba[0]
        points_marker.color.g = color_rgba[1]
        points_marker.color.b = color_rgba[2]
        points_marker.color.a = 1.0

        for t_pt, pos in zip(pred.times, pred.positions):
            pt = Point(x=float(pos[0]), y=float(pos[1]), z=float(pos[2]))

            marker.points.append(pt)
            points_marker.points.append(pt)

            pose = PoseStamped()
            pose.header.frame_id = out_frame_id
            pose.header.stamp = self._stamp_from_sec(float(t_pt))
            pose.pose.position = pt
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)

        marker_pub.publish(marker)
        # path_pub.publish(path)
        self.wls_points_pub.publish(points_marker)
        return path

    async def run_trajectory(self, path):
        try:
            await self.traj_callback(path)
        except Exception as e:
            self.get_logger().error(f'Motion failed: {e}')
        finally:
            self.is_moving = False
            self.goal = None
            self.helix_start = time.perf_counter()

    async def traj_callback(self, msg):
        """
        Check if the given trajectory intersects the y=0 plane.

        Command the robot to move to the intersection point.

        Args:
            msg (Path): A nav_msgs/Path message representing the predicted ball trajectory.

        """
        if not self.is_scene_loaded:
            self.get_logger().warning('Scene not loaded yet')
            return

        self.goal = None

        self.time_debug_arr.append(('before interceptor', time.perf_counter()))

        intersection = self.find_plane_intersection(msg.poses)
        if intersection is None:
            self.get_logger().info('Trajectory does not intersect plane')
            return

        self.goal = Pose()
        self.goal.position.x = float(intersection[0])
        self.goal.position.y = float(intersection[1])
        self.goal.position.z = min(max(float(intersection[2]), 0.2), 0.590)
        self.goal.orientation.x = 0.926
        self.goal.orientation.y = 0.377
        self.goal.orientation.z = 0.008
        self.goal.orientation.w = 0.010
        self.time_debug_arr.append(('after intercept', time.perf_counter()))
        await self.move_to_goal()

    def find_plane_intersection(self, path):
        """
        Find the closest point to where the predicted ball trajectory intersects the y=0 plane.

        The plane is in the robot base frame.

        Args:
            path (list): A list of PoseStamped messages representing the predicted ball trajectory.

        Returns:
            np.ndarray or None: A 3D numpy array representing the intersection point [x, y, z]
            if an intersection is found, otherwise None.

        """
        tolerance = 0.1
        intersection = None
        for i in range(len(path)):
            if math.isclose(path[i].pose.position.y, self.y_plane, rel_tol=0.0, abs_tol=tolerance):
                # Get interception point
                position = path[i].pose.position
                intersection = np.array([position.x, position.y, position.z])
                break
        return intersection

    async def move_to_goal(self):
        """Move EE to the intercept position using the motion planning interface."""
        self.time_debug_arr.append(('before moveit planning', time.perf_counter()))
        goal_traj = await self.motion_interface.plan(start=None, goal=self.goal, cartesian=False)

        self.time_debug_arr.append(('after moveit planning', time.perf_counter()))

        jt = goal_traj.joint_trajectory

        if jt.points:
            last_point = jt.points[-1]
            planned_duration = (
                last_point.time_from_start.sec + last_point.time_from_start.nanosec * 1e-9
            )
            self.get_logger().info(f'Planned trajectory duration: {planned_duration:.5f} sec')

        for i, (action, timestamp) in enumerate(self.time_debug_arr):
            if i == 0:
                delta = 0.0
            else:
                delta = timestamp - self.time_debug_arr[i - 1][1]
            self.get_logger().info(f'{action}: timestamp={timestamp:.4f}s, delta={delta:.4f}s')

        # return to ready position
        time.sleep(0.5)
        await self.motion_interface.move_to_named_config('ready_swat')
        self.goal = None

    def servo_step(self):
        """
        Publish the next target pose for the robot's end-effector in servo mode.

        Follows a helical motion pattern when idle.

        The function computes the next point on the helix based on the elapsed time
        and publishes it to the servo pose topic. If the robot is currently executing
        a goal or moving, it will not publish new poses.
        """
        now = time.perf_counter()
        if not hasattr(self, 'helix_start'):
            self.helix_start = now

        self.helix_t = now - self.helix_start

        if not self.servo_ready or not self.is_scene_loaded:
            return

        now = self.get_clock().now().nanoseconds * 1e-9

        try:
            ee = self.get_ee_position()
        except Exception:
            return

        self.helix_t += 0.05

        if self.goal is None:
            target = self.compute_helix_point(self.helix_t)
            if self.cmd is None or np.linalg.norm(self.cmd - ee) > 0.05:
                self.cmd = ee
            step = target - self.cmd
            n = np.linalg.norm(step)
            max_step = 0.1
            if n > max_step:
                target = self.cmd + step / n * max_step
            self.cmd = target
            self.publish_servo_pose(target)

    def compute_helix_point(self, t: float) -> np.ndarray:
        """
        Compute a point on a helical trajectery for the wandering motion of the robot.

        Args:
            t (float): Time parameter for the helix computation
        Returns:
            np.ndarray: A 3D point on the helix.

        """
        # Ready position
        c = np.array([0.307, 0.0, 0.590])
        return c + np.array([0.0, 0.08 * math.sin(2.0 * t), 0.05 * math.sin(1.2 * t)])

    def publish_servo_pose(self, position):
        """
        Publish the target pose for the robot's end-effector in servo mode.

        Args:
            position (np.ndarray): A 3D numpy array representing the target
            position [x, y, z] for the end-effector.

        """
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base'
        msg.pose.position.x = float(position[0])
        msg.pose.position.y = float(position[1])
        msg.pose.position.z = float(position[2])
        msg.pose.orientation.x = float(self.ee_quat[0])
        msg.pose.orientation.y = float(self.ee_quat[1])
        msg.pose.orientation.z = float(self.ee_quat[2])
        msg.pose.orientation.w = float(self.ee_quat[3])
        self.pose_pub.publish(msg)

    def get_ee_position(self):
        """
        Get the current end-effector position in the robot base frame using TF2.

        Returns:
            np.ndarray: A 3D numpy array representing the end-effector position [x, y, z].

        """
        t = self.tf_buffer.lookup_transform('base', 'fer_link8', rclpy.time.Time())
        p = t.transform.translation
        return np.array([p.x, p.y, p.z])

    def relay_traj(self, msg):
        """
        Relay the incoming joint trajectory message to the output topic.

        The message is relayed only if the robot is not currently executing a goal or moving.

        Args:
            msg (JointTrajectory): The incoming joint trajectory message to be relayed.

        """
        if self.goal is not None or self.is_moving:
            return

        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec = 0
        for p in msg.points:
            p.velocities = [0.0] * len(p.velocities)
        self.traj_out.publish(msg)


def main(args=None):
    """
    Run the swatter node.

    Args:
        args (list[str], optional): Command-line arguments passed to rclpy.

    """
    rclpy.init(args=args)
    node = Swatter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
