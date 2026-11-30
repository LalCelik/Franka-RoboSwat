# Robo Sim
Author: Jared Berry

A simple Gazebo simulation for testing the robo swat code.

## Quickstart
1. Run the following command to run the robot simulation without controllers:
    ```
    ros2 launch robo_sim gazebo.launch.py
    ```
2. Run the following command to run the robot simulation with the gazebo controllers
    ```
    ros2 launch robot_sim gz_ctrl.launch.py
    ```
    After running this command, two controllers should be active. Running `ros2 control list_controllers` should display:
    ```
    fer_arm_controller      joint_trajectory_controller/JointTrajectoryController  active
    joint_state_broadcaster joint_state_broadcaster/JointStateBroadcaster          active
    ```
3. Run the following command to run the entire robo swat simulation with MoveIt:
    ```
    ros2 launch robo_swat robo_sim.launch.py
    ```
4. Balls can be spawned using this service:
    ```
    ros2 service call /spawn_ball std_srvs/srv/Empty
    ```
    Starting ball position and force magnitude can be modified in `sim.yaml`.

Video:

https://github.com/user-attachments/assets/bc188691-f874-4d86-8642-c57ca738d630

## Features
The franka ws we installed from MSR does not build any of the Gazebo simulation stuff, and it is also out of date. This package copies/modifies some of that to work with our current ROS2 build. Main changes:
* A modified launch file for running FER arm in Gazebo.
* A xacro file for accessing Gazebo low-level controllers without using the out-of-date stuff in MSR franka workspace.
* A node that enables a user to spawn ball projectiles. Node also publishes noisy CV position detection estimates of the ball to simulate the CV pose outputs.

## Docs
Create entity Gazebo service:
* https://docs.ros.org/en/jazzy/p/ros_gz_interfaces/srv/SpawnEntity.html
* https://docs.ros.org/en/iron/p/ros_gz_interfaces/interfaces/msg/EntityFactory.html

Apply entity wrench Gazebo:
* https://github.com/gazebosim/ros_gz/issues/566

Gazebo transport for reading ball poses:
* https://gazebosim.org/libs/transport/

## Dependencies
You will need to install:
```
ros-lyrical-gz-ros2-control
```

## Issues
* For some reason, the fixed frame needs to be "base" in rviz for moveit GUI to work. It works fine without publishing a static frame, but there is an error pop up in rviz (not sure if this is a problem). As a temp fix I added a static transform publisher from world -> base in gz_ctrl.launch.xml