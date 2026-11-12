import unittest

from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import launch_testing
from launch_testing.actions import ReadyToTest
import launch_testing.asserts
import launch_testing.markers
from launch_testing_ros.actions import EnableRmwIsolation
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from robotcontrol.motion_planning_interface import MotionPlanningInterface


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the Franka Panda Robot MoveIt demonstration."""
    demo_launch = IncludeLaunchDescription(
        PathJoinSubstitution(
            [FindPackageShare('franka_fer_moveit_config'), 'launch', 'demo.launch.py']
        ),
        launch_arguments={'use_rviz': 'false'}.items(),
    )

    return LaunchDescription(
        [
            EnableRmwIsolation(),
            demo_launch,
            ReadyToTest(),
        ]
    )


class TestPlanning(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        # 1. Load parameters required by MotionPlanningInterface and MotionPlanner
        config_path = (
            f'{FindPackageShare("robotcontrol").find("robotcontrol")}/config/configurations.yaml'
        )

        # Pass configurations.yaml so group_name, link_names, and joint names are loaded
        self.node = rclpy.create_node(
            'test_planning_node', cli_args=['--ros-args', '--params-file', config_path]
        )
        self.mpi = MotionPlanningInterface(self.node)

        # 2. Wait for MoveGroup action server and PlanningScene service to be ready
        self.assertTrue(
            self.node.moveGroup_action_client.wait_for_server(timeout_sec=20.0),
            'MoveGroup action server (/move_action) did not become available.',
        )
        self.assertTrue(
            self.mpi.scene._applyscene_client.wait_for_service(timeout_sec=20.0),
            '/apply_planning_scene service did not become available.',
        )

        # 3. Spin until we receive at least one joint_states message so RobotState has valid data
        executor = SingleThreadedExecutor()
        executor.add_node(self.node)
        attempts = 0
        while self.mpi.state.joint_state is None and attempts < 100:
            executor.spin_once(timeout_sec=0.1)
            attempts += 1
        executor.remove_node(self.node)

        # Controllers must be active before trajectories can be executed
        arm_client = ActionClient(
            self.node,
            FollowJointTrajectory,
            '/fer_arm_controller/follow_joint_trajectory',
        )
        self.assertTrue(
            arm_client.wait_for_server(timeout_sec=30.0),
            'Arm controller action server did not become available.',
        )

        self.assertIsNotNone(
            self.mpi.state.joint_state,
            'Failed to receive joint states from demo robot.',
        )

    def tearDown(self):
        self.node.destroy_node()

    async def _sleep(self, seconds):
        future = rclpy.task.Future()
        timer = self.node.create_timer(
            seconds, lambda: None if future.done() else future.set_result(None)
        )
        await future
        self.node.destroy_timer(timer)

    def test_pose_to_pose(self, launch_service, proc_output):
        async def run_test():
            # Wait 10 seconds for RViz to fully load
            self.node.get_logger().info('Waiting 60 seconds for RViz to fully load...')
            await self._sleep(10.0)

            ready_traj = await self.mpi.move_to_named_config('ready')
            self.node.get_logger().info(f'Ready trajectory: {ready_traj}')
            self.assertIsNotNone(ready_traj)
            self.assertGreater(len(ready_traj.joint_trajectory.points), 0)
            # Offset the current pose so the goal is guaranteed reachable
            current = (await self.mpi.get_fk(config=None))[-1].pose
            target_pose = Pose()
            target_pose.position.x = current.position.x
            target_pose.position.y = current.position.y
            target_pose.position.z = current.position.z + 0.05
            target_pose.orientation = current.orientation

            trajectory = await self.mpi.plan(
                start=None,
                goal=target_pose,
                cartesian=False,
            )
            self.assertIsNotNone(trajectory)
            self.assertGreater(len(trajectory.joint_trajectory.points), 0)

            # FK on the final waypoint must land on the goal pose
            await self.mpi.execute(trajectory)
            await self._sleep(0.5)
            reached = (await self.mpi.get_fk(config=None))[-1].pose

            self.assertAlmostEqual(reached.position.x, target_pose.position.x, delta=0.01)
            self.assertAlmostEqual(reached.position.y, target_pose.position.y, delta=0.01)
            self.assertAlmostEqual(reached.position.z, target_pose.position.z, delta=0.01)

            # Claude contribution: orientation check
            q_reached = [
                reached.orientation.x,
                reached.orientation.y,
                reached.orientation.z,
                reached.orientation.w,
            ]
            q_goal = [
                target_pose.orientation.x,
                target_pose.orientation.y,
                target_pose.orientation.z,
                target_pose.orientation.w,
            ]
            # |dot| near 1 means the same rotation (q and -q are equivalent)
            dot = abs(sum(a * b for a, b in zip(q_reached, q_goal)))
            self.assertGreater(dot, 0.999)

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
                1,  # gripper spawner fails: 'type' param missing in demo config
                -2,  # SIGINT
                -9,  # SIGKILL: launch force-kills slow-to-exit demo nodes
                -15,  # SIGTERM
                -11,  # SIGSEGV: MoveIt move_group known teardown signal
            ],
        )
