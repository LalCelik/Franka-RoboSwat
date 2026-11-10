Call pick service CLI:

`source ./install/setup.bash`

`ros2 launch franka_fer_moveit_config demo.launch.py`
`pkill -9 rviz`

`ros2 launch robotcontrol test.launch.py`

`ros2 service call /pick std_srvs/srv/Empty`

<!-- colcon build && ros2 launch robotcontrol test.launch.py -->

