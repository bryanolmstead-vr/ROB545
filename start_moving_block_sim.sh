#!/usr/bin/env bash

# ROB545 - Unified UF850 Moving Block Simulation
# ROS 2 Jazzy + Gazebo Harmonic + MoveIt Servo

set -eo pipefail

# 1. Load ROS 2 and workspace environment
source /opt/ros/jazzy/setup.bash
source ~/dev_ws/install/setup.bash

LAUNCH_PID=""
MOVE_PID=""

# Stop processes started by this script when exiting
cleanup() {
    trap - INT TERM EXIT
    echo ""
    echo "Stopping the moving block simulation..."

    if [[ -n "$MOVE_PID" ]]; then
        kill -TERM "$MOVE_PID" 2>/dev/null || true
    fi

    if [[ -n "$LAUNCH_PID" ]]; then
        kill -INT "$LAUNCH_PID" 2>/dev/null || true
    fi

    [[ -z "$MOVE_PID" ]] || wait "$MOVE_PID" 2>/dev/null || true
    [[ -z "$LAUNCH_PID" ]] || wait "$LAUNCH_PID" 2>/dev/null || true
}

trap cleanup EXIT INT TERM

echo "========================================="
echo " ROB545 UF850 MOVING BLOCK SIMULATION"
echo "========================================="

# 2. Launch UF850, Gazebo, and MoveIt Servo
echo "[1/3] Launching UF850 simulation..."

ros2 launch rob545_bringup \
    uf850_moveit_gazebo.launch.py \
    show_rviz:=false &

LAUNCH_PID=$!

# 3. Wait for Gazebo's entity creation service
echo "[2/3] Waiting for Gazebo to become ready..."

READY=false

for attempt in $(seq 1 90); do

    if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
        echo "ERROR: Robot launch process exited."
        exit 1
    fi

    if gz service -l 2>/dev/null | grep -q \
        '^/world/default/create$'; then
        READY=true
        break
    fi

    sleep 1
done

if [[ "$READY" != "true" ]]; then
    echo "ERROR: Gazebo world was not ready."
    exit 1
fi

# Allow the simulator to finish initialization
sleep 3

# 4. Spawn the moving block
echo "Spawning block on the table..."

ros2 run ros_gz_sim create \
    --world default \
    --file ~/ROB545/uf850_project/models/block/block.sdf \
    --name block \
    --x 0.30 \
    --y -0.80 \
    --z 1.040

# 5. Start block motion and desired-state publishing
echo "[3/3] Starting block motion and state publisher..."

python3 \
    ~/ROB545/uf850_project/scripts/block_move_publisher.py "$@" &

MOVE_PID=$!

echo ""
echo "========================================="
echo " Simulation started."
echo " UF850 + Gazebo + MoveIt Servo"
echo " Moving block with desired position/velocity publishing"
echo "========================================="
echo ""
echo "Press Ctrl+C to stop."

wait -n "$LAUNCH_PID" "$MOVE_PID"
