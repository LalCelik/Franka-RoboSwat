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

`ros2 run apriltag_ros apriltag_node --ros-args   -r image_rect:=/camera/camera/color/image_raw   -r camera_info:=/camera/camera/color/camera_info   --params-file ~/phd/ws/hw3-pt2/src/F26_hw3_Group2/robo_swat/config/tags.yaml`

Calibration: `ros2 run tf2_ros tf2_echo camera_link tag_0`