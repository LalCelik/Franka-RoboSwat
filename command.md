Call pick service CLI:

`source ./install/setup.bash`

`ros2 launch franka_fer_moveit_config demo.launch.py`
`pkill -9 rviz`

`ros2 launch robotcontrol test.launch.py`

`ros2 service call /pick std_srvs/srv/Empty`

`ruff format . && ruff check --fix`

To run task pep8 formatter: `ctrl + shift + B`

`colcon test --packages-select robotcontrol --event-handlers console_direct+ --pytest-args -k test_pose_to_pose`

<!-- to check if there are errors with the launch
ros2 param get /picker arm_joints.names -->