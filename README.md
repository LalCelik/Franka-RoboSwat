# ME450 Embedded Systems Homework 2
Author: Danish, Lal, Jared, Vankley

Franka motion planning interface for move it, with a pick-and-place demonstration.

Our final project code is on branch `main-project`.

## Quickstart
1. First, run the local Franka demo launch file.
    ```bash
    ros2 launch franka_fer_moveit_config demo.launch.py
    pkill -9 rviz
    ```
2. Use `ros2 launch robotcontrol demo.launch.py` to launch the pick node demo.
3. Use `ros2 service call /pick std_srv/srvs/Empty` to start the pick demo.

4. Here is a video of the demo running in simulation.

https://github.com/user-attachments/assets/ffbbf686-7f8f-478f-8fd1-a71ef3cd124c

5. Here is a video of the demo running in the real world.

https://github.com/user-attachments/assets/a6da8ccd-0926-4fc1-bf78-5aa149dbfe4b


