
running the ball detector:
ros2 run robo_swat pindetector

launch file:
ros2 launch robo_swat roboswat.launch.py


April tag transform from base_link origin:
x: 75mm
z: 55mm

cd ~/ws/hw3
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 run apriltag_ros apriltag_node --ros-args \
  -r image_rect:=/camera/camera/color/image_raw \
  -r camera_info:=/camera/camera/color/camera_info \
  --params-file ~/ws/hw3/src/F26_hw3_Group2/robo_swat/config/tags.yaml

cd ~/ws/hw3
source /opt/ros/lyrical/setup.bash
source install/setup.bash
rviz2