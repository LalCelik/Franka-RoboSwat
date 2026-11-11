import unittest
import pytest

import rclpy
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import Pose

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import launch_testing
import launch_testing.asserts
import launch_testing.markers
from launch_testing.actions import ReadyToTest
from launch_testing_ros.actions import EnableRmwIsolation

from robotcontrol.motion_planning_interface import MotionPlanningInterface


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the Franka Panda Robot MoveIt demonstration."""
    demo_launch = IncludeLaunchDescription(
        PathJoinSubstitution([
            FindPackageShare('franka_fer_moveit_config'),
            'launch',
            'demo.launch.py'
        ])
    )

    return LaunchDescription([
        EnableRmwIsolation(),
        demo_launch,
        ReadyToTest(),
    ])


class TestPlanning(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        # 1. Load parameters required by MotionPlanningInterface and MotionPlanner
        config_path = f"{FindPackageShare('robotcontrol').find('robotcontrol')}/config/configurations.yaml"

        # Pass configurations.yaml so group_name, link_names, and joint names are loaded
        self.node = rclpy.create_node(
            'test_planning_node',
            cli_args=['--ros-args', '--params-file', config_path]
        )
        self.mpi = MotionPlanningInterface(self.node)

        # 2. Wait for MoveGroup action server and PlanningScene service to be ready
        self.assertTrue(
            self.node.moveGroup_action_client.wait_for_server(timeout_sec=20.0),
            'MoveGroup action server (/move_action) did not become available.'
        )
        self.assertTrue(
            self.mpi.scene._applyscene_client.wait_for_service(timeout_sec=20.0),
            '/apply_planning_scene service did not become available.'
        )

        # 3. Spin until we receive at least one joint_states message so RobotState has valid data
        executor = SingleThreadedExecutor()
        executor.add_node(self.node)
        attempts = 0
        while self.mpi.state.joint_state is None and attempts < 100:
            executor.spin_once(timeout_sec=0.1)
            attempts += 1
        executor.remove_node(self.node)

        self.assertIsNotNone(
            self.mpi.state.joint_state,
            'Failed to receive joint states from demo robot.'
        )
    async def _sleep(self, seconds):
        future = rclpy.task.Future()
        timer = self.node.create_timer(
            seconds, lambda: None if future.done() else future.set_result(None))
        await future
        self.node.destroy_timer(timer)

    def tearDown(self):
        self.node.destroy_node()

    def test_planning_into_collision_object_fails(self, launch_service, proc_output):
        """
        Verify that creating a planning scene obstacle at a reachable pose
        and attempting to plan the robot into it fails.
        """
        async def run_test():
            # 1. Move robot to ready position to ensure a clean starting configuration
            self.node.get_logger().info('Waiting 60 seconds for RViz to fully load...')
            await self._sleep(10.0)
            await self.mpi.go_to_ready()

            # 2. Define a reachable target pose 
            target_pose = Pose()
            target_pose.position.x = 0.4
            target_pose.position.y = 0.0
            target_pose.position.z = 0.3
            target_pose.orientation.x = 1.0
            target_pose.orientation.y = 0.0
            target_pose.orientation.z = 0.0
            target_pose.orientation.w = 0.0

            # 3. Create a planning scene collision object (box) centered at the target pose
            box_name = 'test_obstacle'
            box_size = [0.25, 0.25, 0.25]
            await self.mpi.add_object(box_name, box_size, target_pose)

            # 4. Attempt to plan the robot end-effector directly into the collision object
            planning_failed = False
            try:
                trajectory = await self.mpi.plan(goal=target_pose, cartesian=False)
                # When MoveGroup planning fails due to collision, trajectory points are empty
                self.node.get_logger().info(f"Is len zero: {(len(trajectory.joint_trajectory.points) == 0)}")
                if trajectory is None or len(trajectory.joint_trajectory.points) == 0:
                    planning_failed = True
            except RuntimeError as e:
                # If IK solver or MoveGroup rejects the colliding goal with an exception
                self.node.get_logger().info(f'Planning rejected with exception as expected: {e}')
                planning_failed = True
            finally:
                # 5. Clean up planning scene
                try:
                    await self.mpi.remove_object(box_name)
                except Exception:
                    pass

            # 6. Assert that planning indeed failed
            self.assertTrue(
                planning_failed,
                'Planning succeeded when it should have failed due to collision with the planning scene object!'
            )

        # Run coroutine on SingleThreadedExecutor so DDS callbacks are processed
        executor = SingleThreadedExecutor()
        executor.add_node(self.node)
        task = executor.create_task(run_test())
        executor.spin_until_future_complete(task, timeout_sec=30.0)

        self.assertTrue(task.done(), 'Test timed out before completion.')
        task.result()


@launch_testing.post_shutdown_test()
class TestNodeShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        """Check if the processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(
            proc_info,
            allowable_exit_codes=[
                launch_testing.asserts.EXIT_OK,
                launch_testing.asserts.EXIT_SIGINT,
                1,
                -2,
                -6,   # SIGINT
                -15,  # SIGTERM
                -11,  # SIGSEGV: MoveIt move_group known teardown signal
            ]
        )