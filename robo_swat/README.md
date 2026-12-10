
running the ball detector:
ros2 run robo_swat pindetector

launch file:
ros2 launch robo_swat roboswat.launch.py

# Testing the interceptor node
source ~/ws/franka/install/setup.bash

Open terminal window: ros2 launch franka_fer_moveit_config demo.launch.py

Open another terminal window: pkill -9 rvizunch franka_fer_moveit_config demo.launch.py

Open another terminal window: ros2 launch robo_swat interceptor.launch.py

--

At time 0.0
- Translation: [-0.000, 0.015, 0.000]
- Rotation: in Quaternion (xyzw) [-0.497, 0.503, -0.497, 0.503]
- Rotation: in RPY (radian) [-1.572, 0.012, -1.570]
- Rotation: in RPY (degree) [-90.044, 0.681, -89.948]
- Matrix:
  0.001 -0.001  1.000 -0.000
 -1.000  0.012  0.001  0.015
 -0.012 -1.000 -0.001  0.000
  0.000  0.000  0.000  1.000


0.918  0.020 -0.396 -0.239
 -0.008 -0.998 -0.070  0.291
 -0.397  0.067 -0.915  1.510
  0.000  0.000  0.000  1.000


--

April tag transform from base_link origin:
x: 75mm
z: 55mm

ros2 launch franka_fer_moveit_config demo.launch.py
pkill -9 rviz

cd ~/ws/hw3
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch realsense2_camera rs_launch.py    
ros2 run apriltag_ros apriltag_node --ros-args \
  -r image_rect:=/camera/camera/color/image_raw \
  -r camera_info:=/camera/camera/color/camera_info \
  --params-file ~/ws/hw3/src/F26_hw3_Group2/robo_swat/config/tags.yaml

For Danish:
ros2 run apriltag_ros apriltag_node --ros-args \
  -r image_rect:=/camera/camera/color/image_raw \
  -r camera_info:=/camera/camera/color/camera_info \
  --params-file ~/ws/hw3_Group2/src/F26_hw3_Group2/robo_swat/config/tags.yaml

cd ~/ws/hw3
source /opt/ros/lyrical/setup.bash
source install/setup.bash
rviz2

ros2 launch realsense2_camera rs_launch.py

ros2 run tf2_tools view_frames

ros2 run tf2_ros tf2_echo camera_link camera_color_optical_frame

viper pose:
header:
  stamp:
    sec: 1796777079
    nanosec: 685772329
  frame_id: ''
name:
- fer_joint1
- fer_joint2
- fer_joint3
- fer_joint4
- fer_joint5
- fer_joint6
- fer_joint7
- fer_finger_joint1
- fer_finger_joint2
position:
- -0.05073112525219935
- -1.3859519335428927
- 0.07268822103264802
- -2.8483863799119233
- 0.05226710969854472
- 1.4707697498268548
- 0.7128618908917254
- 0.03947748616337776
- 0.03947748616337776



