"""
call computeIK of type GetPositionFK Service

"""

from moveit_msgs.srv import GetPositionFK, GetPositionIK
from moveit_msgs.msg import RobotState 
from sensor_msgs.msg import JointState
from rclpy.node import Node
import rclpy

#TODO async and future stuff

class RobotState():
    """Robot State"""

    def __init__(self, node):
        self.node = node
        self.FK_client = self.node.create_client(GetPositionFK, '/compute_fk')
        self.IK_client = self.node.create_client(GetPositionIK, '/compute_ik')
        self.joint_state = None
        self.frame = 'fer_link0'

        self._joint_state_sub = self.node.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)

    def joint_state_callback(self, msg):
        self.joint_state = msg

    def getIK(self, pose):
        # robot_state = RobotState()
        
        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.robot_state.joint_state = self.joint_state
        if(pose):
            ik.pose_stamped = pose
        else:
            future = ik.pose_stamped = self.getFK(self.joint_state)
            rclpy.spin_until_future_complete(self.node, future) #TODO check this we are checking if node is spinning in the spinny node (check motion planner)
            ik.pose_stamped = future.result().pose_stamped[0]
            ik.pose_stamped.header.frame_id = self.frame
        ik.group_name = 'fer_hand' #check this !!!!! !!!
        #TODO ik.ik_link_names = ['fer_hand', 'fer_leftfinger', 'fer_rightfinger']
        future = self.IK_client.call_async(request)
        return future

    def getFK(self, joint_state):
        request = GetPositionFK.Request()
        request.header.frame_id = self.frame
        # TODO request.fk_link_names = ['fer_hand', 'fer_leftfinger', 'fer_rightfinger']
        # Robot configuration
        if (joint_state is not None):
            request.robot_state.joint_state = joint_state
        else: 
            request.robot_state.joint_state = self.joint_state
        future = self.FK_client.call_async(request)
        return future
        