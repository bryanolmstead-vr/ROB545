#!/usr/bin/env bash

ros2 action send_goal \
  /uf850_traj_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint1, joint2, joint3, joint4, joint5, joint6], points: [{positions: [0.006935447, -0.583553255, -0.877949059, -0.004038590, -0.289129466, 0.009304505], time_from_start: {sec: 5}}]}}"
