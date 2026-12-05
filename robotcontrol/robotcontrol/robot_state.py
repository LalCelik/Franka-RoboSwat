"""
Methods to interact with the robot's state, including computing FK/IK.

SERVICES:
  + compute_fk (GetPositionFK): Service for computing forward kinematics.
  + compute_ik (GetPositionIK): Service for computing inverse kinematics.

SUBSCRIBERS:
  + joint_states (JointState): Subscriber for receiving the robot's joint states.
"""

from moveit_msgs.srv import GetPositionFK
from moveit_msgs.srv import GetPositionIK
import rclpy

# from moveit_msgs.msg import RobotState
from sensor_msgs.msg import JointState


class RobotState:
    """
    Robot State class for interacting with the robot's state.

    Args:
        node (Node): The ROS2 node used for communication with the robot's state services.

    """

    def __init__(self, node):
        self.node = node
        self.FK_client = self.node.create_client(GetPositionFK, 'compute_fk')
        self.IK_client = self.node.create_client(GetPositionIK, 'compute_ik')
        self.joint_state = None

        self.frame = 'fer_link0'

        self._joint_state_sub = self.node.create_subscription(
            JointState, 'joint_states', self.joint_state_callback, 10
        )

    def joint_state_callback(self, msg):
        self.joint_state = msg

    async def getIK(self, pose, group_name, link_names=None):
        """
        Compute the inverse kinematics for the given end-effector pose.

        Args:
            pose (Pose, optional): Desired end-effector pose
            group_name (str): Name of the move group to use for IK
            link_names (list, optional): List of link names for the IK solution (default: None)

        Returns:
            The joint configuration that reaches the given pose (JointState).

        """
        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.robot_state.joint_state = self.joint_state  # initial guess
        if pose is not None:
            ik.pose_stamped.pose = pose
            ik.pose_stamped.header.frame_id = self.frame
            ik.pose_stamped.header.stamp = self.node.get_clock().now().to_msg()
            ik.group_name = group_name
            # ik.ik_link_names = ['fer_hand', 'fer_leftfinger', 'fer_rightfinger']
            ik.ik_link_names = link_names[0]
            ik.timeout = rclpy.duration.Duration(seconds=0.1).to_msg()
            future = await self.IK_client.call_async(request)

            if future.error_code.val != 1:
                raise RuntimeError(f'IK failed {future.error_code}')
            else:
                return future.solution.joint_state
        else:
            return self.joint_state

    async def getFK(self, joint_states, link_names):
        """
        Compute the forward kinematics for the given joint states.

        Args:
            joint_states (JointState): Joint states to evaluate
            link_names (list): List of link names for which to compute the forward kinematics.

        Returns:
            pose (PoseStamped[]): Pose of each link requested

        """
        self.node.get_logger().info(f'joint_states: {self.joint_state}')
        request = GetPositionFK.Request()

        self.node.get_logger().info(f'joint_state: {self.joint_state}')

        if joint_states is not None:
            request.robot_state.joint_state = joint_states
            self.node.get_logger().info(f'joint_states type: {type(joint_states)}')
        else:
            request.robot_state.joint_state = self.joint_state
            self.node.get_logger().info('Config is none, using current joint states: ')
            self.node.get_logger().info(f'{self.joint_state}')
            joint_states = self.joint_state

        request.header.frame_id = joint_states.header.frame_id
        request.header.stamp = joint_states.header.stamp
        request.fk_link_names = link_names
        request.robot_state.joint_state.header.stamp = joint_states.header.stamp
        request.robot_state.joint_state.header.frame_id = joint_states.header.frame_id
        self.node.get_logger().info('Starting FK')
        future = await self.FK_client.call_async(request)
        self.node.get_logger().info('Finished FK')
        return future.pose_stamped
