# ME450 Embedded Systems Final Project
Author: Danish Galebotswe, Lal Celikbilek, Jared Berry, Hsuan-Hui Vankley Yi

A software stack designed for a Franka that turns it into a baseball batting robot. The Franka detects incoming balls using a single RealSense camera, predicts their trajectory using the Weighted Least Squares algorithm, and intercepts them using by switching between MoveIt-Servo and standard MoveIt. 

<p align="center">
  <img src="img/franka_ohtani.jpg" alt="Franka batting robot" width="600">
</p>

## Quickstart
1. Plugin a RealSense D435 camera.
2. Run the local Franka demo launch file (to run in sim).
    ```bash
    ros2 launch franka_fer_moveit_config demo.launch.py
    pkill -9 rviz
    ```
    - To run in hardware, follow the instructions on the [franka notes](https://nu-msr.github.io/ros_notes/ros2/franka.html).
3. For calibration, run `ros2 launch robo_swat calibrator.launch.py`. This will populate the `camera_link_params.yaml` file with the correct transform from the Franka base (world frame) to the RealSense's camera_color_optical_frame. Copy the contents of this file in your `share` directory to the one in your `src/` directory.
4. Use `ros2 launch robo_swat swat.launch.py` to start the batting bot. Rviz will open.
5. Here is a video of the demo running in Rviz:

https://github.com/user-attachments/assets/2edc0f4b-59a0-4c39-b886-ded35a415164

6. Here is a video of the demo running in the real world:

https://github.com/user-attachments/assets/bb3bcab0-d39e-4451-8dbc-6d4b38740c51

## Software Architecture
### Overview
```text
ME450-final-project/
├── robo_swat/                      # batting bot
│   ├── swat.py                     # swatter node
│   ├── detector.py                 # ball detection
│   ├── trajectory_estimators.py    # WLS prediction
│   ├── calibrator.py               # camera calibration
│   ├── config/                     # tags, servo, camera params
│   └── launch/
│       ├── calibrator.launch.py
│       ├── swatter.launch.py
│       └── robo_sim.launch.py
|   └── test/
|       └── test_wls_3d.py          # test 3d prediction
|       └── test_wls_2d.py          # test 2d fitting plane then 3d prediction
|       └──test_wls_2d_estimator.py # test 2d method with trajectory_estimator.py
|
├── robotcontrol/                   # MoveIt motion planning
│   ├── pick.py
│   ├── motion_planning_interface.py
│   ├── planning_scene.py
│   ├── robot_state.py
│   └── launch/
└── robo_sim/                       # Gazebo simulation
    ├── ball_spawner.py
    ├── urdf/
    ├── worlds/
    ├── models/
    └── launch/
```
### Nodes
- `swat.py` - `swatter` is the main node that detects the ball, predicts it's trajectory, and moves to intercept it.
- `calibrator.py` - `calibrator` calibrates the realsense's pose realtive to the base of the Franka, using an Apriltag. Saves the position and orientation to a YAML file that the interceptor loads at startup.

### Launchfiles
- `launch/calibrator.launch.py` - requires t36h11 april tag family to calibrate the position of the camera to the base of the robot
- `launch/swatter.launch.py` - runs the swatter node with the camera for ball detection, path prediction and motion planning.
- `launch/robo_sim.launch.py` - visualization of the robot in gazebo

### Ball Detection
Ball detection is implemented in `Detector` (`robo_swat/detector.py`) and called by the `swatter` node on every synchronized color and depth frame. It uses classical OpenCV:

1. **Depth gating:** Pixels outside a 0.3 to 1.5 m depth window are masked out to remove the background.
2. **Color segmentation:** The blurred image is converted to HSV and thresholded with `cv2.inRange` for the ball colors (blue and lime green).
3. **Ball center:** The largest contour's convex hull is fit with `cv2.fitEllipse`, and the ellipse center is the ball's pixel position `(u, v)`.
4. **Pixel to 3D:** The depth at `(u, v)` is the median of a 7×7 patch of valid depth pixels. With depth $Z$ and the camera ray $(r_x, r_y, r_z)$ from `image_geometry`, the camera-frame point is

$$
X = \frac{r_x}{r_z}\,Z, \qquad Y = \frac{r_y}{r_z}\,Z
$$

5. **Camera to robot frame:** `tf2` transforms the point into the robot `base` frame using the transform from the `calibrator` node.

### Trajectory Prediction (Weighted Least Squares)
Ball trajectory estimation is implemented in `WLSTrajectory Estimator` (`trajectory_estimators.py`) and updated by the `swatter` node (`swat.py`) after transforming each 3D camera detection into the robot `base` frame.

#### Exponential Recency Weighting & WLS Solve
Each measurement is weighted by its age $-\tau_i = t_{\text{last}} - t_i \ge 0$ using `recency_tau_s=0.30` s and normalized by the maximum weight:

$$w_i = \exp\!\left(-\frac{t_{\text{last}} - t_i}{\tau_{\text{recency}}}\right), \qquad \hat{w}_i = \frac{w_i}{\max_j w_j}$$

Using the weighted design matrix $A_w = \operatorname{diag}(\sqrt{\hat{w}})[\mathbf{1}, \boldsymbol{\tau}]$ and weighted targets $B_w = \operatorname{diag}(\sqrt{\hat{w}})P_{\text{corr}}$, `predict()` solves the ridge-regularized normal equations (`ridge=1e-8`) for $\Theta = [\mathbf{p}_0, \mathbf{v}_0]^T$:

$$(A_w^T A_w + \lambda I_2)\,\Theta = A_w^T B_w$$

#### WLS Parameters
| Parameter | Default | Role |
| :--- | :--- | :--- |
| `window_size` | `8` | Max recent frames kept in the sliding window |
| `min_frames` | `5` | Minimum frames required (`> 5` in `swat.py`) before predicting |
| `recency_tau_s` | `0.30` s | Exponential decay constant for recency weighting |
| `reset_timeout` | `0.5` s | Max frame gap before resetting the estimator |
| `ridge` | `1e-8` | Diagonal regularization $\lambda$ for numerical stability |
| `horizon_s` / `dt_step` | `0.80` s / `0.005` s | Rollout horizon and timestep used in `swat.py` |

### Interception

Interception is handled by the `swatter` node (`robo_swat/swat.py`) once the predicted ball path is available:

1. **Intercept point:** The predicted path is scanned for the first point within 0.1 m of the robot's $y = 0$ plane, directly in front of the arm. Formally, the first path point $\mathbf{p}(\tau)$ with

$$
\left| p_y(\tau) - y_{\text{plane}} \right| \le 0.1\ \text{m}
$$

   is the swat target. If the path never reaches the plane, the throw is ignored.
2. **Goal pose:** The target position is used as the goal, with the height clamped to a safe range (0.2 to 0.59 m).
3. **Motion planning:** MoveIt plans a joint-space trajectory to the goal through `MotionPlanningInterface`. While the swat runs, MoveIt Servo output is blocked so the two controllers never fight over the arm.
4. **Return:** After the swat, the arm moves back to the `ready_swat` pose, then MoveIt Servo takes over again to hold the arm near the ready pose until the next throw.

## Test
We've conducted three tests for the trajectory prediction to evaluate path prediction quality. 
- `test_wls_3d.py` - Testing out 3d prediction with wls with 3 and 6 frames to see the error rate difference.
- `test_wls_2d.py` - Testing out fitting plane then predict error rate (better than 3d!)
- `test_wls_2d_estimator.py` - Testing out the 2d method with actual data from `trajectory_estimator.py`

### Lessons Learned
One of the challenges we faced and marginally overcame was reducing latency between path prediction and the command to move the robot to the interception point.

`Moveit Servo`: part of the classroom lessons and homework involved the use of moveit and the MoveGroup action to plan and execute trajectories. To make the franka reach the interception point earlier, the Moveit Servo which works like a teleoperator for either positions or velocities of the robot end effector was used to keep the robot at some speed while waiting for the interception command to arrive.

Synchronization is important. We had a lot of issues using depth measurements until we synchronized the depth and RGB frames. 

`Time Optimal Trajectory Planning`: to also make the robot much faster, time optimal trajectory planning (totp) was implemented to ensure that the robot moved at max and min acceleration all the time.


## Future Improvements

- **Two RealSense cameras:** RealSense depth gets noisier with distance, so a single camera far from the throw limits prediction accuracy. Using two cameras placed closer to the throwing path would give better depth and a more accurate trajectory fit.
- **Thrower tracking:** With two cameras, one could face the audience and detect the person holding the ball. The arm could then pre-position toward the side the throw is likely to come from, which would improve interception.
- **Throws from different angles:** Extending the intercept logic beyond a single plane would let the arm handle balls thrown from varied directions. 
