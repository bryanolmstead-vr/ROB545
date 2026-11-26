
#!/usr/bin/env python3

"""
ROB545 - UF850 PBVS Feedback Monitor

Reads:
    - Moving block pose from Gazebo
    - UF_ROBOT model pose from Gazebo
    - UF850 end-effector pose from ROS TF

Calculates:
    - Target position in ROS link_base frame
    - Cartesian position tracking error
    - Proportional velocity preview

Publishes:
    /pbvs/target_in_base
    /pbvs/velocity_preview
    /pbvs/position_error_m

Logs:
    ~/pbvs_feedback_log.csv

IMPORTANT:
    This script does NOT command the robot.

    The model-to-base rotation defaults to 180 degrees
    about Z, based on the current launch configuration.
    This transform still requires geometric validation.
"""

import csv
import math
import os
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from geometry_msgs.msg import PointStamped, TwistStamped
from std_msgs.msg import Float64

from tf2_ros import Buffer, TransformListener, TransformException

from gz.transport13 import Node as GazeboNode
from gz.msgs10.pose_v_pb2 import Pose_V


def rotate_by_quaternion(vector, quaternion):
    """
    Rotate a 3D vector by a quaternion (x, y, z, w).

    Assumes quaternion is normalized.
    """
    x, y, z, w = quaternion
    vx, vy, vz = vector

    # Normalize to avoid scaling errors.
    norm = math.sqrt(x*x + y*y + z*z + w*w)

    if norm < 1e-12:
        raise ValueError("Invalid zero-length quaternion")

    x /= norm
    y /= norm
    z /= norm
    w /= norm

    # Quaternion rotation matrix.
    r00 = 1 - 2*(y*y + z*z)
    r01 = 2*(x*y - z*w)
    r02 = 2*(x*z + y*w)

    r10 = 2*(x*y + z*w)
    r11 = 1 - 2*(x*x + z*z)
    r12 = 2*(y*z - x*w)

    r20 = 2*(x*z - y*w)
    r21 = 2*(y*z + x*w)
    r22 = 1 - 2*(x*x + y*y)

    return (
        r00*vx + r01*vy + r02*vz,
        r10*vx + r11*vy + r12*vz,
        r20*vx + r21*vy + r22*vz,
    )


def rotate_about_z(vector, angle_rad):
    """Rotate a 3D vector around the Z-axis."""
    x, y, z = vector

    c = math.cos(angle_rad)
    s = math.sin(angle_rad)

    return (
        c*x - s*y,
        s*x + c*y,
        z,
    )


class FeedbackMonitor(Node):

    def __init__(self):
        super().__init__("pbvs_feedback_monitor")

        # -----------------------------------------
        # ROS parameters
        # -----------------------------------------

        self.declare_parameter("block_name", "block")
        self.declare_parameter("robot_model_name", "UF_ROBOT")

        self.declare_parameter(
            "gazebo_pose_topic",
            "/world/default/pose/info"
        )

        self.declare_parameter("base_frame", "link_base")
        self.declare_parameter("ee_frame", "link_eef")

        self.declare_parameter("approach_height_m", 0.15)

        self.declare_parameter("kp_per_s", 0.5)

        self.declare_parameter(
            "max_linear_speed_mps", 0.05
        )

        self.declare_parameter("pose_timeout_s", 2.0)

        # Fixed UF_ROBOT model -> link_base rotation.
        # Our current configuration suggests 180 degrees.
        self.declare_parameter(
            "model_to_base_yaw_deg", 180.0
        )

        self.declare_parameter(
            "csv_path",
            os.path.expanduser("~/pbvs_feedback_log.csv")
        )

        # -----------------------------------------
        # Read parameters
        # -----------------------------------------

        def param(name):
            return self.get_parameter(name).value

        self.block_name = param("block_name")
        self.robot_name = param("robot_model_name")

        self.gazebo_topic = param("gazebo_pose_topic")

        self.base_frame = param("base_frame")
        self.ee_frame = param("ee_frame")

        self.height = float(param("approach_height_m"))
        self.kp = float(param("kp_per_s"))
        self.max_speed = float(param("max_linear_speed_mps"))
        self.pose_timeout = float(param("pose_timeout_s"))

        self.model_to_base_yaw = math.radians(
            float(param("model_to_base_yaw_deg"))
        )

        csv_path = os.path.expanduser(param("csv_path"))

        if self.kp < 0:
            raise ValueError("kp_per_s must be nonnegative")

        if self.max_speed <= 0:
            raise ValueError(
                "max_linear_speed_mps must be positive"
            )

        # -----------------------------------------
        # Store latest Gazebo measurements
        # -----------------------------------------

        self.lock = threading.Lock()

        self.block_pose = None
        self.robot_pose = None

        self.block_time = None
        self.robot_time = None

        # -----------------------------------------
        # ROS publishers
        # -----------------------------------------

        self.target_pub = self.create_publisher(
            PointStamped,
            "/pbvs/target_in_base",
            10
        )

        self.vel_pub = self.create_publisher(
            TwistStamped,
            "/pbvs/velocity_preview",
            10
        )

        self.error_pub = self.create_publisher(
            Float64,
            "/pbvs/position_error_m",
            10
        )

        # -----------------------------------------
        # TF listener
        # -----------------------------------------

        self.tf_buffer = Buffer()

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # -----------------------------------------
        # Gazebo Transport subscriber
        # -----------------------------------------

        self.gz_node = GazeboNode()

        subscribed = self.gz_node.subscribe(
            Pose_V,
            self.gazebo_topic,
            self.gazebo_callback
        )

        if not subscribed:
            raise RuntimeError(
                f"Could not subscribe to {self.gazebo_topic}"
            )

        # -----------------------------------------
        # CSV logging
        # -----------------------------------------

        os.makedirs(
            os.path.dirname(os.path.abspath(csv_path)),
            exist_ok=True
        )

        self.csv_file = open(
            csv_path,
            "w",
            newline=""
        )

        self.writer = csv.writer(self.csv_file)

        self.writer.writerow([
            "time",
            "target_x_base",
            "target_y_base",
            "target_z_base",
            "ee_x_base",
            "ee_y_base",
            "ee_z_base",
            "position_error_m",
            "velocity_x_preview",
            "velocity_y_preview",
            "velocity_z_preview"
        ])

        # -----------------------------------------
        # Monitor loop: 10 Hz
        # -----------------------------------------

        self.timer = self.create_timer(
            0.1,
            self.tick
        )

        self.last_warning_time = 0.0

        self.get_logger().info(
            f"Gazebo topic: {self.gazebo_topic}"
        )

        self.get_logger().info(
            f"Tracking block '{self.block_name}' "
            f"relative to '{self.robot_name}'"
        )

        self.get_logger().info(
            f"Model-to-base Z rotation: "
            f"{math.degrees(self.model_to_base_yaw):.1f} deg"
        )

        self.get_logger().info(
            f"Writing CSV: {csv_path}"
        )

        self.get_logger().info(
            "PREVIEW ONLY - NO ROBOT COMMANDS"
        )

    def warn_throttled(self, message):
        now = time.monotonic()

        if now - self.last_warning_time >= 2.0:
            self.get_logger().warn(message)
            self.last_warning_time = now

    def gazebo_callback(self, msg):
        """
        Receives gz.msgs.Pose_V.

        We use the named block and robot model poses.
        """
        now = time.monotonic()

        with self.lock:

            for pose in msg.pose:

                if pose.name == self.block_name:

                    self.block_pose = (
                        pose.position.x,
                        pose.position.y,
                        pose.position.z
                    )

                    self.block_time = now

                elif pose.name == self.robot_name:

                    position = (
                        pose.position.x,
                        pose.position.y,
                        pose.position.z
                    )

                    orientation = (
                        pose.orientation.x,
                        pose.orientation.y,
                        pose.orientation.z,
                        pose.orientation.w
                    )

                    self.robot_pose = (
                        position,
                        orientation
                    )

                    self.robot_time = now

    def tick(self):

        # -----------------------------------------
        # Copy latest measurements
        # -----------------------------------------

        with self.lock:
            block = self.block_pose
            robot = self.robot_pose

            block_time = self.block_time
            robot_time = self.robot_time

        now = time.monotonic()

        if (
            block is None
            or robot is None
            or block_time is None
            or robot_time is None
        ):
            self.warn_throttled(
                "Waiting for Gazebo block and UF_ROBOT poses"
            )
            return

        if (
            now - block_time > self.pose_timeout
            or now - robot_time > self.pose_timeout
        ):
            self.warn_throttled(
                "Gazebo measurements are stale"
            )
            return

        # -----------------------------------------
        # 1. Define target position in Gazebo world
        # -----------------------------------------

        goal_world = (
            block[0],
            block[1],
            block[2] + self.height
        )

        # -----------------------------------------
        # 2. World -> UF_ROBOT model frame
        # -----------------------------------------

        model_world, q_world_model = robot

        displacement_world = tuple(
            goal_world[i] - model_world[i]
            for i in range(3)
        )

        # Inverse model orientation quaternion.
        q_model_world = (
            -q_world_model[0],
            -q_world_model[1],
            -q_world_model[2],
             q_world_model[3]
        )

        goal_model = rotate_by_quaternion(
            displacement_world,
            q_model_world
        )

        # -----------------------------------------
        # 3. UF_ROBOT model -> link_base
        # -----------------------------------------

        # The fixed joint rotates link_base relative
        # to its parent. To express model-frame
        # coordinates in the base frame, apply
        # the inverse of that rotation.
        #
        # For 180 deg, the inverse has the same
        # effect on XYZ: X and Y change sign.

        goal_base = rotate_about_z(
            goal_model,
            -self.model_to_base_yaw
        )

        # NOTE:
        # This assumes zero model-to-base translation
        # and that the Gazebo model frame corresponds
        # to the parent of the fixed base joint.
        #
        # Both assumptions require verification.

        # -----------------------------------------
        # 4. Get end-effector position in link_base
        # -----------------------------------------

        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.ee_frame,
                Time()
            )

        except TransformException as ex:
            self.warn_throttled(
                f"TF unavailable: {ex}"
            )
            return

        t = transform.transform.translation

        ee_base = (
            t.x,
            t.y,
            t.z
        )

        # -----------------------------------------
        # 5. Calculate Cartesian position error
        # -----------------------------------------

        error = [
            goal_base[i] - ee_base[i]
            for i in range(3)
        ]

        distance = math.sqrt(
            sum(e * e for e in error)
        )

        # -----------------------------------------
        # 6. P controller: velocity preview
        # -----------------------------------------

        velocity = [
            self.kp * e
            for e in error
        ]

        speed = math.sqrt(
            sum(v * v for v in velocity)
        )

        # Limit commanded speed.
        if speed > self.max_speed:
            scale = self.max_speed / speed

            velocity = [
                v * scale
                for v in velocity
            ]

        # -----------------------------------------
        # 7. Publish target in link_base
        # -----------------------------------------

        stamp = self.get_clock().now().to_msg()

        target_msg = PointStamped()

        target_msg.header.stamp = stamp
        target_msg.header.frame_id = self.base_frame

        target_msg.point.x = goal_base[0]
        target_msg.point.y = goal_base[1]
        target_msg.point.z = goal_base[2]

        self.target_pub.publish(target_msg)

        # -----------------------------------------
        # 8. Publish velocity preview
        # -----------------------------------------

        twist = TwistStamped()

        twist.header.stamp = stamp
        twist.header.frame_id = self.base_frame

        twist.twist.linear.x = velocity[0]
        twist.twist.linear.y = velocity[1]
        twist.twist.linear.z = velocity[2]

        # No orientation controller yet.
        twist.twist.angular.x = 0.0
        twist.twist.angular.y = 0.0
        twist.twist.angular.z = 0.0

        self.vel_pub.publish(twist)

        # -----------------------------------------
        # 9. Publish position error
        # -----------------------------------------

        error_msg = Float64()
        error_msg.data = distance

        self.error_pub.publish(error_msg)

        # -----------------------------------------
        # 10. Save CSV data
        # -----------------------------------------

        self.writer.writerow([
            f"{time.time():.3f}",
            *[f"{x:.5f}" for x in goal_base],
            *[f"{x:.5f}" for x in ee_base],
            f"{distance:.5f}",
            *[f"{x:.5f}" for x in velocity]
        ])

        self.csv_file.flush()

        # -----------------------------------------
        # 11. Display feedback
        # -----------------------------------------

        self.get_logger().info(
            f"error={distance:.3f} m | "
            f"target_base="
            f"{tuple(round(x, 3) for x in goal_base)} | "
            f"EE_base="
            f"{tuple(round(x, 3) for x in ee_base)} | "
            f"velocity PREVIEW="
            f"{tuple(round(x, 3) for x in velocity)} m/s",
            throttle_duration_sec=1.0
        )

    def close_csv(self):
        if hasattr(self, "csv_file"):
            if not self.csv_file.closed:
                self.csv_file.close()


def main():

    rclpy.init()

    node = None

    try:
        node = FeedbackMonitor()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if node is not None:
            node.close_csv()
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
