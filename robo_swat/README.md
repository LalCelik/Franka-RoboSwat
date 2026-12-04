
running the ball detector:
ros2 run robo_swat pindetector

launch file:
ros2 launch robo_swat roboswat.launch.py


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

# Camera Intrinsic Calibration
https://docs.ros.org/en/lyrical/p/camera_calibration/doc/tutorial_stereo.html

https://github.com/realsenseai/realsense-ros/tree/ros2-master#start-the-camera-node


rs-enumerate-devices

realsense-viewer

sudo apt-get update
sudo apt-get install librealsense2-dkms librealsense2-utils
realsense-viewer

ros2 launch realsense2_camera rs_launch.py