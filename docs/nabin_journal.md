# Nabin _ROB545 Final Project Journal
### 10/27/2026 Nabin

Gazebo block creation and predefined trajectory

I successfully created and spawned a block in the UF850 Gazebo simulation using ROS 2 Jazzy and Gazebo Harmonic. The block was defined using an SDF model and spawned into the existing /world/default environment containing the UF850 robot and table.

I verified that the block could be moved by calling Gazebo's /world/default/set_pose service. The service returned data: true, and the block visibly changed position.

I then developed a Python script (move_block.py) to move the block automatically along a predefined sinusoidal trajectory on the X-axis. The block moves back and forth between approximately 0.5 m and 0.6 m, with a nominal trajectory period of 8 seconds.

Results:

Block creation and spawning were successful.

Manual position control through the Gazebo service worked.

The Python script successfully produced continuous back-and-forth movement.

Gazebo remained responsive during the test.

The movement was moderately smooth, with some visible discontinuities.

Current limitations and next steps:

The Python script currently uses repeated gz service calls through subprocesses to update the block's position. This introduces overhead and may contribute to uneven movement.

I confirmed that the ROS 2 ros_gz_interfaces/srv/SetEntityPose interface is installed. The next step is to test communication through ros_gz_bridge and implement a ROS 2 Python node for more efficient trajectory updates.

This work addresses the initial moving-object simulation problem. Camera integration, PBVS, and UF850 tracking control have not yet been implemented.

**Moving Block Simulation and PBVS Feedback**

Continued developing the moving-object tracking system using ROS 2 Jazzy, Gazebo Harmonic, and the simulated UF850 robot.

- Updated `move_block.py` to move the block continuously along a circular trajectory using Gazebo Transport. The trajectory has a radius of 0.04 m and a period of 16 seconds.
- Updated the block SDF model to keep it stationary under physics while allowing scripted position updates.
- Developed and tested `pbvs_feedback_monitor.py` to obtain the moving block's pose from Gazebo and transform its position into the UF850 `link_base` coordinate frame.
- Implemented position-error calculations and Cartesian velocity previews for PBVS control.
- Investigated coordinate-frame transformations, TF publishing, and synchronization between Gazebo simulation time and ROS 2.

**MoveIt Planning and Collision Checking**

- Added the tabletop as collision geometry in MoveIt's planning scene.
- Verified collision detection using a temporary test obstacle and MoveIt's state-validity service.
- Developed `cartesian_path_test.py` and successfully computed a collision-checked 1 cm Cartesian path without executing robot motion.
- Investigated the MoveIt Servo planning-scene monitor. Independent confirmation of Servo's internal collision geometry remains incomplete.

### 11/25/2026 Nabin

**PBVS Controller Implementation and Robot Motion**

Developed and tested `moving_block_servo.py`, which uses PBVS position error to generate Cartesian velocity commands for the simulated UF850 through MoveIt Servo.

- Implemented proportional Cartesian velocity control with configurable speed and runtime limits.
- Added target-feedback timeout checks, TF freshness validation, dry-run mode, and automatic zero-velocity commands during shutdown.
- Resolved startup issues by allowing the controller to wait for fresh target and end-effector transformations before initiating motion.
- Verified that the controller receives continuously updated target positions from the moving block.
- Successfully performed a 2-second motion test at a commanded maximum Cartesian speed of 0.005 m/s.
- Successfully completed a 5-second test at the same speed. During the test, the end effector moved from approximately `(0.475, 0.006, 0.231)` m to `(0.470, 0.016, 0.230)` m in the robot-base frame.
- Confirmed that the robot remained stationary after the initial motion test and that the controller completed the longer test with zero-velocity shutdown commands.

**Current Status**

The Gazebo moving-block simulation, PBVS position feedback, Cartesian velocity controller, and UF850 motion interface are working together. The robot has demonstrated short-duration closed-loop movement toward a moving target.

**Remaining Work**

- Extend the controller to continuous moving-target tracking.
- Evaluate tracking error and controller performance using logged experimental data.
- Verify collision handling throughout longer movements.
- Integrate camera-based object detection and pose estimation to replace direct access to the block's simulated pose.
