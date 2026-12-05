
running the ball detector:
ros2 run robo_swat pindetector

launch file:
ros2 launch robo_swat roboswat.launch.py

# Testing the interceptor node
source ~/ws/franka/install/setup.bash

Open terminal window: ros2 launch franka_fer_moveit_config demo.launch.py

Open another terminal window: pkill -9 rviz

Open another terminal window: ros2 launch robo_swat interceptor.launch.py

