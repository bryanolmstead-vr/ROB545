#!/usr/bin/env python3
"""Move a Gazebo block on a circular path and publish its desired state.

Publishes the point above the block for the TCP to track and the block's
translational velocity, both expressed in ``link_base``. The block trajectory
is generated here, so position and velocity come from the same time sample.
"""

import math
import multiprocessing
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, Vector3Stamped

from gz.transport13 import Node as GazeboNode
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.boolean_pb2 import Boolean


def rotate_by_quaternion(vector, quaternion):
    """Rotate a vector by a normalized (x, y, z, w) quaternion."""
    x, y, z, w = quaternion
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if norm < 1e-12:
        raise ValueError("Invalid zero-length robot orientation quaternion")
    x, y, z, w = x/norm, y/norm, z/norm, w/norm

    vx, vy, vz = vector
    return (
        (1 - 2*(y*y + z*z))*vx + 2*(x*y - z*w)*vy + 2*(x*z + y*w)*vz,
        2*(x*y + z*w)*vx + (1 - 2*(x*x + z*z))*vy + 2*(y*z - x*w)*vz,
        2*(x*z - y*w)*vx + 2*(y*z + x*w)*vy + (1 - 2*(x*x + y*y))*vz,
    )


def rotate_about_z(vector, angle):
    x, y, z = vector
    c, s = math.cos(angle), math.sin(angle)
    return c*x - s*y, s*x + c*y, z


def gazebo_motion_worker(config, start_time):
    """Drive Gazebo from an isolated process so service waits cannot stall ROS."""
    gz_node = GazeboNode()
    interval = config["update_interval_s"]
    period = config["period_s"]
    omega = 0.0 if period is None else 2.0 * math.pi / period
    next_update = time.monotonic()
    report_at = next_update + 2.0
    failed = 0
    last_result = "waiting for first request"

    while True:
        elapsed = time.monotonic() - start_time
        angle = omega * elapsed
        request = Pose()
        request.name = config["block_name"]
        request.position.x = config["center_x"] + config["radius_x"] * math.cos(angle)
        request.position.y = config["center_y"] + config["radius_y"] * math.sin(angle)
        request.position.z = config["block_z"]
        request.orientation.w = 1.0

        request_started = time.monotonic()
        try:
            result, response = gz_node.request(
                config["gazebo_set_pose_service"], request, Pose, Boolean,
                config["service_timeout_ms"]
            )
            response_data = getattr(response, "data", None)
        except Exception as exc:
            result, response, response_data = False, None, None
            last_result = f"request exception: {exc}"
        request_ms = (time.monotonic() - request_started) * 1000.0

        if result and response is not None and response.data:
            last_result = f"accepted ({request_ms:.1f} ms)"
            if period is None:
                return
        else:
            failed += 1
            if response is not None and not result:
                last_result = (
                    f"transport={result!r}, response.data={response_data!r}, "
                    f"request={request_ms:.1f} ms"
                )
            elif response is None:
                last_result = f"no response, request={request_ms:.1f} ms"
            else:
                last_result = f"response.data={response_data!r}"

        now = time.monotonic()
        if now >= report_at:
            if failed:
                print(
                    "[block_move_publisher] "
                    f"Gazebo pose update failures={failed}; latest: {last_result}",
                    flush=True,
                )
            failed = 0
            report_at = now + 2.0

        next_update += interval
        delay = next_update - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        else:
            next_update = time.monotonic()


class BlockMovePublisher(Node):
    def __init__(self):
        super().__init__("block_move_publisher")

        defaults = {
            "block_name": "block",
            "robot_model_name": "UF_ROBOT",
            "gazebo_pose_topic": "/world/default/pose/info",
            "gazebo_set_pose_service": "/world/default/set_pose/blocking",
            "base_frame": "link_base",
            "position_topic": "/block/target_position",
            "velocity_topic": "/block/target_velocity",
            "center_x": 0.30,
            "center_y": -0.80,
            "radius_x": 0.04,
            "radius_y": 0.04,
            # Backward compatibility: nonnegative radius sets both radii.
            "radius": -1.0,
            "block_z": 1.040,
            "approach_height_m": 0.15,
            "linear_speed_mps": 0.015707963267948967,
            "update_interval_s": 0.01,
            "model_to_base_yaw_deg": 180.0,
            "service_timeout_ms": 2000,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value

        self.block_name = p("block_name")
        self.robot_name = p("robot_model_name")
        self.pose_topic = p("gazebo_pose_topic")
        self.set_pose_service = p("gazebo_set_pose_service")
        self.base_frame = p("base_frame")
        self.interval = float(p("update_interval_s"))
        self.radius_x = float(p("radius_x"))
        self.radius_y = float(p("radius_y"))
        legacy_radius = float(p("radius"))
        if legacy_radius >= 0.0:
            self.radius_x = legacy_radius
            self.radius_y = legacy_radius
            self.get_logger().warning(
                "Parameter 'radius' is deprecated; use 'radius_x' and 'radius_y'"
            )
        self.speed = float(p("linear_speed_mps"))
        self.center_x = float(p("center_x"))
        self.center_y = float(p("center_y"))
        self.block_z = float(p("block_z"))
        self.approach_height = float(p("approach_height_m"))
        self.model_to_base_yaw = math.radians(float(p("model_to_base_yaw_deg")))
        self.service_timeout_ms = int(p("service_timeout_ms"))
        self.get_logger().info(
            "Block target parameters: "
            f"center_x={self.center_x:.3f}, center_y={self.center_y:.3f}, "
            f"block_z={self.block_z:.3f}, "
            f"approach_height_m={self.approach_height:.3f}"
        )
        if (
            self.radius_x < 0.0
            or self.radius_y < 0.0
            or self.speed <= 0.0
            or self.interval <= 0.0
        ):
            raise ValueError(
                "radii must be nonnegative; linear_speed_mps and "
                "update_interval_s must be positive"
            )
        largest_radius = max(self.radius_x, self.radius_y)
        self.period = (
            None if largest_radius == 0.0
            else 2.0 * math.pi * largest_radius / self.speed
        )

        self.position_pub = self.create_publisher(PointStamped, p("position_topic"), 10)
        self.velocity_pub = self.create_publisher(Vector3Stamped, p("velocity_topic"), 10)

        self.lock = threading.Lock()
        self.robot_pose = None
        self.start_time = time.monotonic()
        self.gz_pose_node = GazeboNode()
        if not self.gz_pose_node.subscribe(
            Pose_V, self.pose_topic, self.pose_callback
        ):
            raise RuntimeError(f"Could not subscribe to Gazebo topic {self.pose_topic}")

        if self.period is None:
            path_description = "static block target"
        else:
            path_description = (
                f"ellipse radii=({self.radius_x:.3f}, {self.radius_y:.3f}) m, "
                f"peak speed={self.speed:.4f} m/s, period={self.period:.2f} s"
            )
        self.get_logger().info(
            f"Publishing target position and velocity in {self.base_frame}; "
            f"{path_description}, updates={1/self.interval:.1f} Hz"
        )

        self.gazebo_config = {
            "block_name": self.block_name,
            "gazebo_set_pose_service": self.set_pose_service,
            "center_x": self.center_x,
            "center_y": self.center_y,
            "radius_x": self.radius_x,
            "radius_y": self.radius_y,
            "block_z": self.block_z,
            "period_s": self.period,
            "update_interval_s": self.interval,
            "service_timeout_ms": self.service_timeout_ms,
        }

    def pose_callback(self, msg):
        with self.lock:
            if self.robot_pose is not None:
                return  # Base is static; retain the startup model pose.
            for pose in msg.pose:
                if pose.name == self.robot_name:
                    self.robot_pose = (
                        (pose.position.x, pose.position.y, pose.position.z),
                        (pose.orientation.x, pose.orientation.y,
                         pose.orientation.z, pose.orientation.w),
                    )
                    self.get_logger().info(
                        f"Captured static Gazebo pose for {self.robot_name}"
                    )
                    break

    def desired_state(self, elapsed, robot_pose):
        omega = 0.0 if self.period is None else 2.0 * math.pi / self.period
        angle = omega * elapsed
        x = self.center_x + self.radius_x * math.cos(angle)
        y = self.center_y + self.radius_y * math.sin(angle)
        vx = -self.radius_x * omega * math.sin(angle)
        vy = self.radius_y * omega * math.cos(angle)

        model_position, model_orientation = robot_pose
        goal_world = (x, y, self.block_z + self.approach_height)
        displacement_world = tuple(
            goal_world[i] - model_position[i] for i in range(3)
        )
        q_inverse = (-model_orientation[0], -model_orientation[1],
                     -model_orientation[2], model_orientation[3])
        goal_model = rotate_by_quaternion(displacement_world, q_inverse)
        goal_base = rotate_about_z(goal_model, -self.model_to_base_yaw)

        velocity_model = rotate_by_quaternion((vx, vy, 0.0), q_inverse)
        velocity_base = rotate_about_z(velocity_model, -self.model_to_base_yaw)
        return (x, y), (vx, vy), goal_base, velocity_base

    def publish_loop(self):
        next_update = time.monotonic()
        while rclpy.ok():
            with self.lock:
                robot_pose = self.robot_pose
            if robot_pose is None:
                time.sleep(0.05)
                continue

            elapsed = time.monotonic() - self.start_time
            (x, y), _, goal_base, velocity_base = self.desired_state(
                elapsed, robot_pose
            )

            stamp = self.get_clock().now().to_msg()
            position_msg = PointStamped()
            position_msg.header.stamp = stamp
            position_msg.header.frame_id = self.base_frame
            position_msg.point.x, position_msg.point.y, position_msg.point.z = goal_base
            velocity_msg = Vector3Stamped()
            velocity_msg.header.stamp = stamp
            velocity_msg.header.frame_id = self.base_frame
            velocity_msg.vector.x, velocity_msg.vector.y, velocity_msg.vector.z = velocity_base
            self.position_pub.publish(position_msg)
            self.velocity_pub.publish(velocity_msg)

            next_update += self.interval
            delay = next_update - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_update = time.monotonic()

def main(args=None):
    rclpy.init(args=args)
    node = None
    worker = None
    try:
        node = BlockMovePublisher()
        process_context = multiprocessing.get_context("spawn")
        worker = process_context.Process(
            target=gazebo_motion_worker,
            args=(node.gazebo_config, node.start_time),
            daemon=True,
        )
        worker.start()
        node.publish_loop()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        if worker is not None and worker.is_alive():
            worker.terminate()
            worker.join(timeout=2.0)
        if node is not None:
            node.destroy_node()


if __name__ == "__main__":
    main()
