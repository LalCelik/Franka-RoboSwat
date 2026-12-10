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
import time


import numpy as np
import math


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

        #  TODO: Make param
        self._session_timeout = 2.0

        self.get_logger().info('swatter: base-frame version')

        self.trajectory_published = False
        self._last_detection_time = None

        # Nodes from Intercept: 
        self.callback_group = MutuallyExclusiveCallbackGroup()
        # self.traj_sub = self.create_subscription(Path, '/ball_trajectory/wls_path', self.traj_callback, 10, callback_group=self.callback_group)
        self.y_plane = 0.0
        self.goal = None
        self.motion_interface = MotionPlanningInterface(self)
        self.tf_static_broadcaster = StaticTransformBroadcaster(self)

        # TODO: have a parameter that calls a config file of the camera_link
        self.declare_parameter('camera_link_position', [1.132, 0.811, 0.325]) # add defaults
        self.camera_link_position = self.get_parameter('camera_link_position').value

        self.declare_parameter('camera_link_orientation', [0.330, 0.618, -0.629, -0.338]) # add defaults
        self.camera_link_orientation = self.get_parameter('camera_link_orientation').value
        # self.base_to_camera()
        self.cam_links = {}
        for c in ('cam1','cam2'):
            self.declare_parameter(f'{c}_link_position',[0.0,0.0,0.0])
            self.declare_parameter(f'{c}_link_orientation',[0.0,0.0,0.0,1.0])
            self.cam_links[c] = (self.get_parameter(f'{c}_link_position').value,self.get_parameter(f'{c}_link_orientation').value)
        self.base_to_camera()
        self.is_scene_loaded = False
        self.startup_timer = self.create_timer(1.0, self.startup, callback_group=self.callback_group)
        self.is_moving = False

        self.time_debug_arr = []

    async def startup(self):
        '''Runs once, one second after the node starts'''
        self.startup_timer.cancel()
        await self.motion_interface.scene.load_scene()
        self.is_scene_loaded = True
        self.get_logger().info('Scene loaded')

    # def base_to_camera(self):
    #     """Broadcast a static transform from the base to the camera_link"""
    #     t = TransformStamped()
    #     t.header.stamp = self.get_clock().now().to_msg()
    #     t.header.frame_id = 'base'
    #     t.child_frame_id = 'camera_link'
    #     t.transform.translation.x = float(self.camera_link_position[0])
    #     t.transform.translation.y = float(self.camera_link_position[1])
    #     t.transform.translation.z = float(self.camera_link_position[2])
    #     t.transform.rotation.x = float(self.camera_link_orientation[0])
    #     t.transform.rotation.y = float(self.camera_link_orientation[1])
    #     t.transform.rotation.z = float(self.camera_link_orientation[2])
    #     t.transform.rotation.w = float(self.camera_link_orientation[3])
    #     self.tf_static_broadcaster.sendTransform(t)

    def base_to_camera(self):
        """Broadcast a static transform from the base to each camera_link"""
        ts = []
        for c,(p,q) in self.cam_links.items():
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = 'base'
            t.child_frame_id = f'{c}_link'
            t.transform.translation.x = float(p[0])
            t.transform.translation.y = float(p[1])
            t.transform.translation.z = float(p[2])
            t.transform.rotation.x = float(q[0])
            t.transform.rotation.y = float(q[1])
            t.transform.rotation.z = float(q[2])
            t.transform.rotation.w = float(q[3])
            ts.append(t)
        self.tf_static_broadcaster.sendTransform(ts)

    async def traj_callback(self, msg):
        if not self.is_scene_loaded:
            self.get_logger().warning('Scene not loaded yet :()')
            return

        self.get_logger().info('Received a path!!!')
        # close_value = []
        self.goal = None
        pose_msg = msg.poses
        tolerance = 0.1
        self.time_debug_arr.append(("before interceptor",time.perf_counter()))
        
        for i in range(len(pose_msg)):
            if (math.isclose(pose_msg[i].pose.position.y, self.y_plane, rel_tol=0.0, abs_tol=tolerance)):
                # move to that pose
                # change the quartenion
                self.get_logger().info('Foound a point close to y=0 plane on the path')
                self.goal = Pose()
                self.goal.position = pose_msg[i].pose.position
                self.goal.position.z = max(pose_msg[i].pose.position.z, 0.2)
                # keep the same quartenion as the ready position: 0.924, -0.383, -0.000, -0.000
                self.goal.orientation.x = 0.924
                self.goal.orientation.y = -0.383
                self.goal.orientation.z = -0.000
                self.goal.orientation.w = -0.000
                break

        if self.goal is not None:
            self.get_logger().info("Found a point close to the y=0 plane in the threshold hold set")
            self.time_debug_arr.append(("after intercept",time.perf_counter()))
            await self.move_to_goal()
            return
                # command to move to the x, y, z

        self.get_logger().info("No point close to the y=0 plane in the threshold hold set")

    async def move_to_goal(self):
        self.get_logger().info("Planning path!")
        self.time_debug_arr.append(("before moveit planning",time.perf_counter()))
        goal_traj = await self.motion_interface.plan(
                    start=None, goal=self.goal, cartesian=True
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
        await self.motion_interface.execute(goal_traj)
        self.time_debug_arr.append(("after execution",time.perf_counter()))


        for i, (action, timestamp) in enumerate(self.time_debug_arr):
            if i == 0:
                delta = 0.0
            else:
                delta = timestamp - self.time_debug_arr[i - 1][1]

            self.get_logger().info(
                f"{action}: timestamp={timestamp:.4f}s, delta={delta:.4f}s"
            )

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

        # X = ray[0] * depth
        # Y = ray[1] * depth
        # Z = depth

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
        path =self._publish_prediction(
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
        self.executor.create_task(self.run_trajectory, path)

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
