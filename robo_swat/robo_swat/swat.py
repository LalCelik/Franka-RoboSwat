import rclpy
from rclpy.node import Node

from sensor_msgs.msg import CameraInfo, Image
from builtin_interfaces.msg import Time
from image_geometry import PinholeCameraModel
from cv_bridge import CvBridge
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point, PointStamped, Pose
from robo_swat.detector import Detector
from robo_swat.trajectory_estimators import EKFTrajectoryEstimator, WLSTrajectoryEstimator
import cv2
from geometry_msgs.msg import TransformStamped, PoseStamped
from nav_msgs.msg import Path
from tf2_ros import TransformBroadcaster,Buffer,TransformListener
import tf2_geometry_msgs
import message_filters
from builtin_interfaces.msg import Duration
from collections import deque
from robotcontrol.motion_planning_interface import MotionPlanningInterface
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from moveit_msgs.srv import ServoCommandType
import time
from trajectory_msgs.msg import JointTrajectory
from sensor_msgs.msg import JointState


import numpy as np
import math

from enum import Enum

class SwatState(Enum):
    IDLE = 0
    MOVING = 1
    RETURNING = 2


class Swatter(Node):
    def __init__(self):
        super().__init__("swatter")

        self.camera_model = PinholeCameraModel()
        self.rgb_recieved = False

        self.bridge = CvBridge()
        self.depth_image = None
        # self.ekf = EKFTrajectoryEstimator()
        self.wls = WLSTrajectoryEstimator()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer,self)

        self.cam_info_sub = self.create_subscription(CameraInfo, "/camera/camera/color/camera_info", self.info_callback, 10)

        # self.create_subscription(Image,'/camera/camera/color/image_raw',self.rgb_callback,10)
        # self.depth_sub = self.create_subscription(Image, "/camera/camera/aligned_depth_to_color/image_raw", self.depth_callback,10,)

        rgb_sub = message_filters.Subscriber(self,Image,'/camera/camera/color/image_raw')
        depth_sub = message_filters.Subscriber(self,Image,'/camera/camera/aligned_depth_to_color/image_raw')
        # The largest timestep allowed between frames is less than frame period, so frames should be matched...
        self.sync = message_filters.ApproximateTimeSynchronizer([rgb_sub,depth_sub],10,0.02)
        self.sync.registerCallback(self.sync_callback)

        self.header = None
        self.tf_broadcaster = TransformBroadcaster(self)

        # RViz visualization markers for both methods
        self.ekf_marker_pub = self.create_publisher(Marker, '/ball_trajectory/ekf', 10)
        self.wls_marker_pub = self.create_publisher(Marker, '/ball_trajectory/wls', 10)

        # Timed trajectory paths for downstream robotcontrol nodes
        self.ekf_path_pub = self.create_publisher(Path, '/ball_trajectory/ekf_path', 10)
        self.wls_path_pub = self.create_publisher(Path, '/ball_trajectory/wls_path', 10)

        self.point_pub = self.create_publisher(
            Marker,
            '/projectile/world_points',
            10,
        )

        self.wls_points_pub = self.create_publisher(
            Marker, '/ball_trajectory/wls_points', 10
        )

        self._image = self.create_publisher(Image,'/projectile/image',10)
        self._point = self.create_publisher(PointStamped,'/projectile/points',10)
        self.traj_pub = self.create_publisher(Marker,'/ball_trajectory',10)
        self.detected_marker_pub = self.create_publisher(Marker, '/projectile/detected_points_marker', 10)

        self.detected_points = []
        self.detected_points = deque(maxlen=40)
        self.rgb = None
        self.detector = Detector()
        self.detected_pt = []
        self.last_point = None
        self.ee_quat = [0.926, 0.377, 0.008, 0.010]
        # self.ee_quat = [0.924,-0.383,0.0,0.0]

        #  TODO: Make param
        self._session_timeout = 2.0

        self.get_logger().info('swatter: base-frame version')

        self.trajectory_published = False
        self._last_detection_time = None

        # Nodes from Intercept:
        self.callback_group = MutuallyExclusiveCallbackGroup()
        # self.traj_sub = self.create_subscription(Path, '/ball_trajectory/wls_path', self.traj_callback, 10, callback_group=self.callback_group)

        # Interception ellipsoid in robot base frame
        self.declare_parameter('ellipsoid_center', [0.40, 0.0, 0.0])
        self.declare_parameter('ellipsoid_axes', [0.30, 0.30, 0.40])
        self.ellipsoid_center = np.array(self.get_parameter('ellipsoid_center').value,dtype=float)
        self.ellipsoid_axes = np.array(self.get_parameter('ellipsoid_axes').value,dtype=float)

        # RViz ellipsoid visualization
        self.ellipsoid_marker_pub = self.create_publisher(
            Marker,
            '/swatter/interception_ellipsoid',
            10
        )

        self.ellipsoid_timer = self.create_timer(
            1.0,
            self.publish_ellipsoid_marker
        )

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
        self.is_moving = False
        self.time_debug_arr = []

        #timing error
        self.traj_out = self.create_publisher(JointTrajectory,'/fer_arm_controller/joint_trajectory',10)
        self.traj_in = self.create_subscription(JointTrajectory,'/servo_traj',self.relay_traj,10)

        # self.waypoints = [
        #     np.array([0.307,0.05,0.590]),
        #     np.array([0.307,0.035,0.625]),
        #     np.array([0.307,0.0,0.640]),
        #     np.array([0.307,-0.035,0.625]),
        #     np.array([0.307,-0.05,0.590]),
        #     np.array([0.307,-0.035,0.555]),
        #     np.array([0.307,0.0,0.540]),
        #     np.array([0.307,0.035,0.555]),
        # ]

        # self.wp_index = 0
        # self.wandering = False
        # self.declare_parameter('wander',False)
        # self.stop_count = 0
        self.last_seen = 0.0
        self.pose_pub = self.create_publisher(PoseStamped,'/servo_node/pose_target_cmds',10)
        self.switch_client = self.create_client(ServoCommandType,'/servo_node/switch_command_type')
        self.servo_timer = self.create_timer(0.01, self.servo_step)
        self.min_frames_init_guess = 2

        self.state = SwatState.IDLE
        self.servo_ready = False
        self.hold_pose = None          # latched EE pos while waiting for WLS min_frames
        self.intercept_target = None   # 3D intercept point on/inside ellipsoid
        self.helix_t = 0.0             # phase/time parameter for helical IDLE motion
        self.cmd = None
        self.y_plane = 0.0

    async def startup(self):
        '''Runs once, one second after the node starts'''
        self.startup_timer.cancel()
        await self.motion_interface.scene.load_scene()
        self.is_scene_loaded = True
        self.get_logger().info('Scene loaded')

        #servo client
        # if self.switch_client.wait_for_service(timeout_sec=5.0):
        #     req = ServoCommandType.Request()
        #     req.command_type = 2
        #     self.switch_client.call_async(req)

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
                
        # if self.switch_client.wait_for_service(timeout_sec=5.0):
        #     req = ServoCommandType.Request()
        #     req.command_type = 2  # POSE
        #     res = await self.switch_client.call_async(req)
        #     self.servo_ready = bool(res.success)
        #     self.get_logger().info(f'Servo POSE mode active: {self.servo_ready}')
        # else:
        #     self.get_logger().error('/servo_node/switch_command_type service unavailable')
    
    async def default_state(self, path):
        start = JointState()
        start.name = ['fer_joint1','fer_joint2','fer_joint3','fer_joint4','fer_joint5','fer_joint6','fer_joint7','fer_finger_joint1','fer_finger_joint2']
        try:
            goal_traj = await self.motion_interface.plan(start=start,goal=self.goal,cartesian=False)
        except Exception as e:
            self.get_logger().error(f'Motion failed: {e}')
        finally:
            self.is_moving = False
            self.goal = None
            self.helix_start = time.perf_counter()
    
    def get_ee_position(self):
        
        t = self.tf_buffer.lookup_transform('base','fer_link8',rclpy.time.Time())
        p = t.transform.translation
        r = t.transform.rotation

        # self.ee_quat = [0.924,-0.383,0.0,0.0]
        
        # if not hasattr(self,'ee_quat'):
        #     self.ee_quat = [r.x,r.y,r.z,r.w]
        return np.array([p.x,p.y,p.z])

    # def relay_traj(self,msg):

    #     msg.header.stamp.sec = 0
    #     msg.header.stamp.nanosec = 0
    #     for p in msg.points:
    #         p.velocities = [0.0]*len(p.velocities)
    #     self.traj_out.publish(msg)

    def relay_traj(self,msg):
        if self.goal is not None or self.is_moving:
            return

        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec = 0
        for p in msg.points:
            p.velocities = [0.0]*len(p.velocities)
        self.traj_out.publish(msg)

    def publish_servo_pose(self,position):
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


    def compute_helix_point(self, t: float) -> np.ndarray:
        # if len(self.wls.buffer) < self.min_frames_init_guess:
        #     return self.get_ee_position()
        
        # x = self.wls.buffer[self.min_frames_init_guess - 1][1][0]
        # y = self.wls.buffer[self.min_frames_init_guess - 1][1][1]
        # z = self.wls.buffer[self.min_frames_init_guess - 1][1][2]

        # c = self.ellipsoid_center + np.array([0.0, 0.0, 0.50])
        
        # Ready position
        c = np.array([0.307,0.0,0.590])
        return c+np.array([0.0,0.08*math.sin(2.0*t),0.05*math.sin(1.2*t)])
        # return [x,y,z]
    

    # def servo_step(self):
    #     # if not self.get_parameter('wander').value:
    #     #     return
    #     now = self.get_clock().now().nanoseconds*1e-9
    #     try:
    #         ee = self.get_ee_position()
    #     except Exception:
    #         return
    #     if not self.wandering:
    #         if self.stop_count > 0:
    #             self.stop_count -= 1
    #             self.publish_servo_pose(ee)
    #         elif not self.is_moving and now - self.last_seen > 2.0:
    #             self.wandering = True
    #         return
    #     wp = self.waypoints[self.wp_index]
    #     if np.linalg.norm(wp-ee) < 0.03:
    #         self.wp_index = (self.wp_index+1)%len(self.waypoints)
    #         wp = self.waypoints[self.wp_index]
    #     self.publish_servo_pose(wp)

    def servo_step(self):
        now = time.perf_counter()

        if not hasattr(self, 'helix_start'):
            self.helix_start = now

        self.helix_t = now - self.helix_start

        if not self.servo_ready or not self.is_scene_loaded:
            return
        
        # if self.is_moving:
        #     return

        now = self.get_clock().now().nanoseconds * 1e-9
        try:
            ee = self.get_ee_position()
        except Exception:
            return

        # SwatState.IDLE: helical motion on the ellipsoid above z = 0.2
        self.helix_t += 0.05

        if self.goal is None:            
            #   do moveit_servo!!!!!!!
            # remember to cancel timer in regular moveit planning

            target = self.compute_helix_point(self.helix_t)
            if self.cmd is None or np.linalg.norm(self.cmd-ee) > 0.05:
                self.cmd = ee
            step = target-self.cmd
            n = np.linalg.norm(step)
            max_step = 0.1
            if n > max_step:
                target = self.cmd+step/n * max_step
            self.cmd = target
            self.publish_servo_pose(target)
    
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

    def find_plane_intersection(self, path):
        tolerance = 0.1
        intersection = None
        for i in range(len(path)):
            if (math.isclose(path[i].pose.position.y, self.y_plane, rel_tol=0.0, abs_tol=tolerance)):
                # Get interception point
                self.get_logger().info('Foound a point close to y=0 plane on the y_planepath')
                position = path[i].pose.position

                intersection = np.array([position.x, position.y, position.z])
                break
        return intersection

    def find_ellipsoid_intersection(self, path):
        """
        Find the first point where the predicted ball trajectory
        enters an ellipsoid in the robot base frame.
        """

        center = self.ellipsoid_center
        axes = self.ellipsoid_axes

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

            # Line segment between consecutive trajectory points
            d = p1 - p0

            # Normalize coordinates relative to ellipsoid
            r = (p0 - center) / axes
            v = d / axes

            # Ellipsoid equation:
            # x^2/a^2 + y^2/b^2 + z^2/c^2 = 1

            a = np.dot(v, v)
            b = 2.0 * np.dot(r, v)
            c = np.dot(r, r) - 1.0

            # If starting point is already inside
            if c <= 0:
                return p0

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

            # First intersection along the segment
            for t in sorted(roots):

                if 0.0 <= t <= 1.0:

                    intersection = p0 + t * d

                    self.get_logger().info(
                        f"Ellipsoid intersection: {intersection}"
                    )

                    return intersection

        return None

    async def traj_callback(self, msg):

        if not self.is_scene_loaded:
            self.get_logger().warning('Scene not loaded yet')
            return

        self.get_logger().info('Received a path!!!')

        self.goal = None

        self.time_debug_arr.append(
            ("before interceptor", time.perf_counter())
        )

        # intersection = self.find_ellipsoid_intersection(msg)
        intersection = self.find_plane_intersection(msg.poses)

        if intersection is None:

            self.get_logger().info(
                "Trajectory does not intersect ellipsoid"
            )

            return

        self.goal = Pose()

        self.goal.position.x = float(intersection[0])
        self.goal.position.y = float(intersection[1])
        # self.goal.position.z = max(float(intersection[2]), 0.2) - 0.05
        self.goal.position.z = min(max(float(intersection[2]), 0.2), 0.590)

        # self.goal.orientation.x = 0.924
        # self.goal.orientation.y = -0.383
        # self.goal.orientation.z = 0.0
        # self.goal.orientation.w = 0.0
        self.goal.orientation.x = 0.926
        self.goal.orientation.y = 0.377
        self.goal.orientation.z = 0.008
        self.goal.orientation.w = 0.010

        self.get_logger().info(
            "Ball enters ellipsoid. Planning interception!"
        )

        self.time_debug_arr.append(
            ("after intercept", time.perf_counter())
        )

        await self.move_to_goal()

    async def move_to_goal(self):
        self.get_logger().info("Planning path!")
        self.time_debug_arr.append(("before moveit planning",time.perf_counter()))
        goal_traj = await self.motion_interface.plan(
                    start=None, goal=self.goal, cartesian=False
                )

        self.time_debug_arr.append(("after moveit planning",time.perf_counter()))

        jt = goal_traj.joint_trajectory

        if jt.points:
            last_point = jt.points[-1]
            planned_duration = (
                last_point.time_from_start.sec
                + last_point.time_from_start.nanosec * 1e-9
            )

            self.get_logger().info(
                f"Planned trajectory duratin: {planned_duration:.5f} sec"
            )

        self.get_logger().info("Executing trajectory!")
        self.time_debug_arr.append(("before execution",time.perf_counter()))
        # await self.motion_interface.execute(goal_traj)
        self.time_debug_arr.append(("after execution",time.perf_counter()))


        for i, (action, timestamp) in enumerate(self.time_debug_arr):
            if i == 0:
                delta = 0.0
            else:
                delta = timestamp - self.time_debug_arr[i - 1][1]

            self.get_logger().info(
                f"{action}: timestamp={timestamp:.4f}s, delta={delta:.4f}s"
            )

        #return to ready position
        time.sleep(0.5)
        # await self.motion_interface.move_to_named_config("ready")
        await self.motion_interface.move_to_named_config("ready_swat")
        self.goal = None

    def info_callback(self, img):
        '''Recieve the camera information'''
        self.camera_model.fromCameraInfo(img)
        self.rgb_recieved = True
        # self.get_logger().info("rgb received")

    def sync_callback(self, rgb_msg, depth_msg):
        '''Called with a color and a depth image taken at the same time'''
        self.depth_callback(depth_msg)  # depth first -> main() triggers on self.rgb
        self.rgb_callback(rgb_msg)

        # If been more than session timeout, a new throw has begun
        current_time = rgb_msg.header.stamp.sec + rgb_msg.header.stamp.nanosec * 1e-9

        self.convert_image(current_time)

    def rgb_callback(self, msg):
        '''The color image'''
        self.rgb = self.bridge.imgmsg_to_cv2(msg,'bgr8')
        self.header = msg.header

    def depth_callback(self, msg):
        '''The aligned depth image'''
        # img to numpy array (opencv uses numpy apparently)
        # desired_encoding="passthrough": convert to numpy array while still keeping the pixel encoding
        self.depth_image = self.bridge.imgmsg_to_cv2(msg,'passthrough')
        # self.get_logger().info("depth received")

    def pixel_to_3d(self, u, v):

        if self.depth_image is None or not self.rgb_recieved:
            return None

        # check img size
        height, width = self.depth_image.shape[:2]
        if not (0 <= u < width and 0 <= v < height):
            return None

        # depth at pixel (u, v)
        # depth = self.depth_image[v, u]
        patch = self.depth_image[max(v-3,0):v+4 ,max(u-3,0):u+4]
        vals = patch[patch > 0]
        if vals.size == 0:
            return None
        depth = np.median(vals)

        # TODO to meters. not sure what type of data realsense sends so convert both. can check later
        if self.depth_image.dtype == np.uint16:
            depth = float(depth) * 0.001
        elif self.depth_image.dtype == np.float32:
            depth = float(depth)
        else:
            # self.get_logger().error("depth convert didnt work")
            return None

        # check invalid depth
        if not np.isfinite(depth) or depth <= 0:
            return None

        # pixel to 3d
        ray = self.camera_model.projectPixelTo3dRay((u, v))

        # X = ray[0] * depth
        # Y = ray[1] * depth
        # Z = depth

        # depth += 0.02 - 0.078  # depth is to the ball surface; add the radius to reach the center
        X = ray[0]/ray[2] * depth
        Y = ray[1]/ray[2] * depth
        Z = depth

        return X, Y, Z

    def convert_image(self, current_time):
        result_img, center = self.detector.process(self.rgb, self.depth_image)

        ##### Debug code for detections, maybe it slows down stuff?
        # combined = np.hstack((self.rgb, result_img))
        # cv2.imshow('mask',combined)
        # cv2.waitKey(1)

        # image_message = self.bridge.cv2_to_imgmsg(combined,'bgr8')
        # image_message.header = self.header
        # self._image.publish(image_message)
        #####

        if center is None:
            return

        # self.wandering = False
        # self.stop_count = 5
        self.last_seen = self.get_clock().now().nanoseconds*1e-9

        if self.state == SwatState.IDLE:
            self.state = SwatState.MOVING
            self.hold_pose = None
            self.intercept_target = None

        # convert here
        u, v = center
        point = self.pixel_to_3d(u,v)

        if point is None:
            return

        x, y, z = point

        # the time the last frame was detected
        if (self._last_detection_time is not None
                        and current_time - self._last_detection_time > self._session_timeout):
            self.trajectory_published = False
            self.wls.reset()

        if (self._last_detection_time is not None
                        and current_time - self._last_detection_time > self._session_timeout):
            self.trajectory_published = False
            self.intercept_target = None
            self.hold_pose = None
            self.wls.reset()
        self._last_detection_time = current_time

        self.ball_tf(x,y,z)

        # self._point.publish(Point(x=float(x), y=float(y), z=float(z)))
        if self.header is not None and (
            self.header.stamp.sec != 0 or self.header.stamp.nanosec != 0
        ):
            t = self.header.stamp.sec + self.header.stamp.nanosec * 1e-9
        else:
            t = self.get_clock().now().nanoseconds * 1e-9

        p = PointStamped()

        pos = (x, y, z)
        src_frame_id = self.header.frame_id if self.header is not None else 'camera_color_optical_frame'
        try:
            p.point = self.to_base(pos, src_frame_id)
        except Exception:
            return
        p.header.stamp = self.get_clock().now().to_msg()

        msg_b = self.create_marker(p)
        self.point_pub.publish(msg_b)

        self.publish_detected_point_markers(p)
        self.publish_ellipsoid_marker()

        # self.time_debug_arr.append(("detected points published",time.perf_counter()))

        self.detected_pt.append((x, y, z, t))
        p_update = [p.point.x, p.point.y, p.point.z]
        # self.ekf.update(p_update, t)
        self.wls.update(p_update, t)
        self.wls.fit_plane()
        if not self.trajectory_published and len(self.wls.buffer) > self.wls.min_frames:
            self.get_logger().info('Publishing trajectories yay!')
            self.publish_trajectories()
            self.trajectory_published = True

    def create_marker(self, p):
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

    def ball_tf(self,x,y,z):
        t = TransformStamped()
        t.header = self.header
        t.child_frame_id = 'ball'
        t.transform.translation.x = float(x)
        t.transform.translation.y = float(y)
        t.transform.translation.z = float(z)
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)

    def _stamp_from_sec(self, t_sec):
        """Convert float seconds to a ROS2 Time message."""
        sec = int(t_sec)
        nanosec = int(round((t_sec - sec) * 1e9))
        if nanosec >= 1_000_000_000:
            sec += 1
            nanosec -= 1_000_000_000
        return Time(sec=sec, nanosec=nanosec)

    def to_base(self,pos,frame_id):
        # print("ball to base")
        ps = PointStamped()
        ps.header.frame_id = frame_id
        ps.point.x,ps.point.y,ps.point.z = float(pos[0]),float(pos[1]),float(pos[2])
        return self.tf_buffer.transform(ps,'base').point

    def _publish_prediction(self, pred, marker_pub, path_pub, ns, color_rgba):
        """Publish a TrajectoryPrediction as both a Marker LINE_STRIP and a nav_msgs/Path."""
        if pred is None:
            return

        src_frame_id = self.header.frame_id if self.header is not None else 'camera_color_optical_frame'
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
            pt = Point(
                x=float(pos[0]),
                y=float(pos[1]),
                z=float(pos[2])
            )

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

    def publish_trajectories(self):
        """Roll out and publish both EKF and WLS trajectory predictions."""
        # ekf_pred = self.ekf.predict(horizon_s=0.20, dt_step=0.004)
        wls_pred = self.wls.predict(horizon_s=0.80, dt_step=0.005)
        self.time_debug_arr.append(("after prediction",time.perf_counter()))

        # self._publish_prediction(
        #     ekf_pred,
        #     self.ekf_marker_pub,
        #     self.ekf_path_pub,
        #     ns='ball_trajectory_ekf',
        #     color_rgba=(0.0, 0.8, 1.0, 1.0),  # Cyan for EKF
        # )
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
        self.servo_timer = self.create_timer(0.01, self.servo_step) # TODO: Make timer period param

        # if ekf_pred is not None and wls_pred is not None:
        #     ekf_end = ekf_pred.positions[-1]
        #     wls_end = wls_pred.positions[-1]
            # self.get_logger().info(
            #     f'EKF +200ms=({ekf_end[0]:.3f},{ekf_end[1]:.3f},{ekf_end[2]:.3f}) '
            #     f'| WLS +200ms=({wls_end[0]:.3f},{wls_end[1]:.3f},{wls_end[2]:.3f})'
            # )

    def publish_detected_point_markers(self, p):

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

    def publish_ellipsoid_marker(self):

        marker = Marker()

        marker.header.frame_id = 'base'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'interception_ellipsoid'
        marker.id = 0

        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        # Ellipsoid center
        marker.pose.position.x = float(self.ellipsoid_center[0])
        marker.pose.position.y = float(self.ellipsoid_center[1])
        marker.pose.position.z = float(self.ellipsoid_center[2])

        # No rotation: axes align with base frame X/Y/Z
        marker.pose.orientation.w = 1.0

        # Marker scale is DIAMETER, not radius
        marker.scale.x = float(self.ellipsoid_axes[0] * 2.0)
        marker.scale.y = float(self.ellipsoid_axes[1] * 2.0)
        marker.scale.z = float(self.ellipsoid_axes[2] * 2.0)

        # Color: cyan
        marker.color.r = 0.0
        marker.color.g = 0.8
        marker.color.b = 1.0
        marker.color.a = 0.3

        marker.lifetime.sec = 0

        self.ellipsoid_marker_pub.publish(marker)


def main(args=None):
    """
    Run the picker node.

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