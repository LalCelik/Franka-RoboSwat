```ros2 action send_goal \
  /fer_arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  '{
    trajectory: {
      joint_names: [
        "fer_joint1",
        "fer_joint2",
        "fer_joint3",
        "fer_joint4",
        "fer_joint5",
        "fer_joint6",
        "fer_joint7"
      ],
      points: [
        {
          positions: [0.0, -0.7854, 0.0, -2.3562, 0.0, 1.5708, 0.7854],
          time_from_start: {sec: 0, nanosec: 1}
        },
        {
          positions: [0.2, -0.7854, 0.0, -2.3562, 0.0, 1.5708, 0.7854],
          time_from_start: {sec: 4, nanosec: 0}
        }
      ]
    }
  }' \
  --feedback```