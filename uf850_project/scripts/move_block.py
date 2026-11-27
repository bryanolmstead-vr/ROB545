
#!/usr/bin/env python3

"""
ROB545 - Moving Block in Gazebo Harmonic

Uses a persistent Gazebo Transport client to move
a block along a circular trajectory.
"""

import math
import time

from gz.transport13 import Node
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.boolean_pb2 import Boolean


# -------------------------------------------
# Gazebo configuration
# -------------------------------------------

MODEL_NAME = "block"
SERVICE = "/world/default/set_pose"

# -------------------------------------------
# Circular trajectory
# -------------------------------------------

CENTER_X = 0.30
CENTER_Y = -0.80
RADIUS = 0.04
Z = 1.040

PERIOD = 16.0

# Target: 20 updates per second
UPDATE_INTERVAL = 0.05

# Maximum service response time in milliseconds
SERVICE_TIMEOUT_MS = 500


def main():

    # Create one persistent Gazebo Transport node
    gz_node = Node()

    print("ROB545 - Moving Block Controller", flush=True)
    print(f"Gazebo service: {SERVICE}", flush=True)
    print("Using persistent Gazebo Transport", flush=True)

    start_time = time.monotonic()
    next_update = start_time

    successes = 0
    failures = 0
    last_report = start_time

    try:
        while True:

            now = time.monotonic()
            elapsed = now - start_time

            # -----------------------------------
            # Calculate circular position
            # -----------------------------------

            angle = 2.0 * math.pi * elapsed / PERIOD

            x = CENTER_X + RADIUS * math.cos(angle)
            y = CENTER_Y + RADIUS * math.sin(angle)

            # -----------------------------------
            # Construct Gazebo Pose message
            # -----------------------------------

            request = Pose()

            request.name = MODEL_NAME

            request.position.x = x
            request.position.y = y
            request.position.z = Z

            request.orientation.x = 0.0
            request.orientation.y = 0.0
            request.orientation.z = 0.0
            request.orientation.w = 1.0

            # -----------------------------------
            # Send request to Gazebo
            # -----------------------------------

            try:
                result, response = gz_node.request(
                    SERVICE,
                    request,
                    Pose,
                    Boolean,
                    SERVICE_TIMEOUT_MS
                )

                if result and response.data:
                    successes += 1
                else:
                    failures += 1

            except Exception as exc:
                failures += 1
                print(
                    f"Gazebo request error: {exc}",
                    flush=True
                )

            # -----------------------------------
            # Print performance every 2 seconds
            # -----------------------------------

            now = time.monotonic()

            if now - last_report >= 2.0:

                total = successes + failures
                success_pct = (
                    100.0 * successes / total
                    if total > 0 else 0.0
                )

                print(
                    f"Time: {elapsed:.2f} s | "
                    f"X: {x:.4f} m | "
                    f"Y: {y:.4f} m | "
                    f"Success: {success_pct:.1f}% | "
                    f"Updates: {successes} | "
                    f"Failures: {failures}",
                    flush=True
                )

                successes = 0
                failures = 0
                last_report = now

            # -----------------------------------
            # Maintain update schedule
            # -----------------------------------

            next_update += UPDATE_INTERVAL

            # If delayed, resume from current time.
            if next_update < time.monotonic():
                next_update = time.monotonic()

            remaining = next_update - time.monotonic()

            if remaining > 0:
                time.sleep(remaining)

    except KeyboardInterrupt:
        print("\nBlock movement stopped.", flush=True)


if __name__ == "__main__":
    main()
