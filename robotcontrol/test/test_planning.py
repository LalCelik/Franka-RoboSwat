# import unittest
# import pytest
# import rclpy
# from rclpy.duration import Duration
# from launch import LaunchDescription
# from launch.actions import IncludeLaunchDescription
# from launch.substitutions import PathJoinSubstitution
# from launch_ros.substitutions import FindPackageShare
# from launch_ros.actions import Node
# import launch_testing

# import launch_testing.asserts
# import launch_testing.markers
# from launch_testing.actions import ReadyToTest
# from launch_testing_ros.actions import EnableRmwIsolation

# from robotcontrol.motion_planning_interface import MotionPlanningInterface

# # Mark the launch description generation as a launch test
# # keep_alive keeps the launch running until the tests finish, even if every launched process exits
# @pytest.mark.launch_test
# @launch_testing.markers.keep_alive
# def generate_test_description():
    
#     return (
#         LaunchDescription([
#             EnableRmwIsolation(), # Isolate tests from regular ROS nodes
#             IncludeLaunchDescription(
#                 PathJoinSubstitution([
#                     FindPackageShare('robotcontrol'),
#                     'launch',
#                     'test.launch.py'
#                 ])
#             ), # Launch actions you want to run during the test
#                        # To test a particular launch file, IncludeLaunchDescription()
#             ReadyToTest() # Enable the tests to begin
#             ]),
#             # Here is a dictionary of additional arguments to pass to test functions
#             # You could, for example, store the Node Action in a variable and pass it to the test
#             # functions.
#             # {'my_argument':  additional_argument}
#             )
# # The above returns the launch description. Now it's time for the test
# # The goal is essentially to create a node that can then be used in all tests to
# # call services and subscribe/publish messages
# # unlike a regular node, it is often useful to not subclass node but rather
# # just create it. It is also useful (and necessary) to spin_once() as needed
# class TestPlanning(unittest.TestCase):
#     @classmethod
#     def setUpClass(cls):
#         """Runs one time, when the testcase is loaded"""
#         rclpy.init()

#     @classmethod
#     def tearDownClass(cls):
#         """ Runs one time, when testcase is unloaded"""
#         rclpy.shutdown()

#     def setUp(self):
#         """Runs before every test"""
#         # so before every test, we create a new node
#         self.node = rclpy.create_node('test_node')

#     def tearDown(self):
#         """Runs after every test"""
#         # so after every test we destroy the node
#         # Is a new node necessary for each test, or could we
#         # create the nodes when we setupClass?
#         self.node.destroy_node()

#     def test_planning(self, launch_service, proc_output):
#         """In UnitTest, any function starting with "test" is run as a test

#            Args:
#               launch_service - information about the launch
#               proc_output - this object streams the output (if any) from the running process
#         """
#         # Here you can use self.node to publish and subscribe
#         # launch_testing_ros.WaitForTopics waits for something to be published on a topic
#         # You can check and verify output with proc_output. launch/launch_testing has more information
#         start_time = self.node.get_clock().now()
#         self.motion_planning_interface = MotionPlannerInterface(self)

#         # Create a planning scene object
#         await self.motion_planning_interface.add_object('box', [0.1, 0.1, 0.1], [0.7, 0.5, 0.5])

#         # use the position of the  object for the robot
#         goal = PoseStamped()
#         await self.motion_planning_interface.plan()

#         # get planner result if failed

#         # assert the condition

#         while not condition_is_met():
#         # Always specify a timeout for rclpy.spin_once(): if no ROS events happen it will
#         # block forever (but if no events happen that is a bug and the test should fail)
#             rclpy.spin_once(self.node, timeout_sec=0.1)
#             if self.node.get_clock().now() - start_time > Duration(seconds=1.0):
#                 break
#         assert condition_is_met()

# # Check the exit codes of the nodes to ensure they exited cleanly
# @launch_testing.post_shutdown_test()
# class TestNodeShutdown(unittest.TestCase):
#     def test_exit_codes(self, proc_info):
#         """Check if the process exited cleanly"""
#         launch_testing.asserts.assertExitCodes(proc_info)

