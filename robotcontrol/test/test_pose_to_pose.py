# Copyright 2025 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# import math
import time
import unittest
from robotcontrol.motion_planning_interface import MotionPlanningInterface

from geometry_msgs.msg import Pose, Point, Quaternion
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing
from launch_testing.actions import ReadyToTest
import launch_testing.markers
from launch_testing_ros.actions import EnableRmwIsolation
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from std_srvs.srv import Empty
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    return LaunchDescription(
        [
            EnableRmwIsolation(),
            Node(
                package='robotcontrol',
                executable='mpi_tester',
                parameters=[
                    {
                        # TODO
                    }
                ],
            ),
            ReadyToTest(),
        ]
    )


class TestPoseToPose(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_pose_to_pose')
        self.mpi = MotionPlanningInterface(self.node)
        self.executer = SingleThreadedExecutor()
        self.executer.add_node(self.node)

    def tearDown(self):
        self.executer.remove_node(self.node)
        self.executer.shutdown()
        self.node.destroy_node()

    def run_ros(self, coroutine):
        task = self.executer.create_task(coroutine)
        self.executer.spin_until_future_complete(task)
        return task.result()

    def test_pose_to_pose(self):
        self.run_ros(self._pose_to_pose())
        
    async def _pose_to_pose(self):
        # Define goal pose
        pose_to_pose_goal = Pose()
        pose_to_pose_goal.position = Point()
        pose_to_pose_goal.position.x = 0.0
        pose_to_pose_goal.position.y = 0.6
        pose_to_pose_goal.position.z = 0.4
        pose_to_pose_goal.orientation = Quaternion()

        await self.mpi.go_to_ready()
        pose_to_pose_traj = await self.mpi.plan(start=None, goal=pose_to_pose_goal, cartesian=False)
        goal_handle, result_response = await self.mpi.execute(pose_to_pose_traj)

        if not goal_handle.accepted:
            raise RuntimeError("Goal rejected")

        status = result_response.status

        curr_pose = self.mpi.get_fk()
        self.assertEqual(curr_pose, pose_to_pose_goal, "Current pose matches the goal")
        self.assertEqual(status, 1, "Pose to pose execution succeeded")   


@launch_testing.post_shutdown_test()
class TestSimulationShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)



# try:
#     planning
# except:
#     self.node.get_logger().error("Print error code")
# finally:
#     return (empty trajectory)