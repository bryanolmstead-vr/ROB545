
#!/usr/bin/env python3

"""
ROB545 - UF850 Moving Block Cartesian Controller

Subscribes:
    /pbvs/target_in_base

Reads:
    link_base -> link_eef from ROS TF

Publishes (only when motion enabled):
    /servo_server/delta_twist_cmds

Default mode: DRY RUN (no robot motion).
"""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from geometry_msgs.msg import PointStamped, TwistStamped

from tf2_ros import Buffer, TransformListener, TransformException
from moveit_msgs.srv import ServoCommandType


class MovingBlockServo(Node):

    def __init__(self):
        super().__init__("moving_block_servo")
        
        self.set_parameters([
            rclpy.parameter.Parameter(
                 "use_sim_time",
                 value=True
            )
])
        self.declare_parameter("enable_motion", False)
        self.declare_parameter("kp", 0.5)
        self.declare_parameter("max_speed", 0.01)
        self.declare_parameter("max_runtime", 5.0)
        self.declare_parameter("target_timeout", 0.5)
        self.declare_parameter("max_initial_error", 0.7)

        self.enable_motion = bool(
            self.get_parameter("enable_motion").value
        )
        self.kp = float(self.get_parameter("kp").value)
        self.max_speed = float(
            self.get_parameter("max_speed").value
        )
        self.max_runtime = float(
            self.get_parameter("max_runtime").value
        )
        self.target_timeout = float(
            self.get_parameter("target_timeout").value
        )
        self.max_initial_error = float(
            self.get_parameter("max_initial_error").value
        )

        self.target = None
        self.target_received_at = None
        self.started_at = None
        self.done = False
        self.initial_error_checked = False
        self.last_log_at = 0.0

        self.create_subscription(
            PointStamped,
            "/pbvs/target_in_base",
            self.target_callback,
            10
        )

        self.cmd_pub = self.create_publisher(
            TwistStamped,
            "/servo_server/delta_twist_cmds",
            10
        )

        self.switch_client = self.create_client(
            ServoCommandType,
            "/servo_server/switch_command_type"
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        self.timer = self.create_timer(
            0.05, self.control_step
        )

        if self.enable_motion:
            self.get_logger().warn(
                "MOTION ENABLED: 5-second low-speed test"
            )
        else:
            self.get_logger().info(
                "DRY RUN: Robot motion disabled"
            )

    def target_callback(self, msg):

        if msg.header.frame_id != "link_base":
            self.get_logger().error(
                "Target must be expressed in link_base"
            )
            self.stop()
            return

        p = msg.point

        if not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
            self.get_logger().error("Invalid target position")
            self.stop()
            return

        self.target = (p.x, p.y, p.z)
        self.target_received_at = time.monotonic()

    def publish_velocity(self, vx, vy, vz):

        if not self.enable_motion:
            return

        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "link_base"

        msg.twist.linear.x = vx
        msg.twist.linear.y = vy
        msg.twist.linear.z = vz

        msg.twist.angular.x = 0.0
        msg.twist.angular.y = 0.0
        msg.twist.angular.z = 0.0

        self.cmd_pub.publish(msg)

    def enable_twist_mode(self):

        if not self.enable_motion:
            return

        if not self.switch_client.wait_for_service(
            timeout_sec=5.0
        ):
            raise RuntimeError(
                "MoveIt Servo switching service unavailable"
            )

        request = ServoCommandType.Request()
        request.command_type = ServoCommandType.Request.TWIST

        future = self.switch_client.call_async(request)

        rclpy.spin_until_future_complete(
            self, future, timeout_sec=5.0
        )

        if (
            not future.done()
            or future.result() is None
            or not future.result().success
        ):
            raise RuntimeError(
                "Could not switch MoveIt Servo to Twist mode"
            )

        self.get_logger().info("Servo Twist mode enabled")

    def control_step(self):

        if self.done:
            return

        now = time.monotonic()

        # Wait for the initial target and TF.

        # Wait for a target and fresh TF before starting.
        if self.started_at is None:

            if self.target is None:
                return

            if (
                self.target_received_at is None
                or now - self.target_received_at > self.target_timeout
            ):
                return

            try:
                transform = self.tf_buffer.lookup_transform(
                    "link_base", "link_eef", Time()
                )
            except TransformException:
                return

            tf_stamp = Time.from_msg(transform.header.stamp)
            tf_age = (
                self.get_clock().now() - tf_stamp
            ).nanoseconds / 1e9

            if tf_age < -0.05 or tf_age > 0.2:
                return

            self.started_at = now
            self.get_logger().info(
                "Fresh target and end-effector TF available"
            )

        # Limit test duration.
        if now - self.started_at >= self.max_runtime:
            self.get_logger().info(
                "Test duration reached; stopping"
            )
            self.stop()
            return

        # Stop if target measurements become stale.
        if (
            self.target is None
            or self.target_received_at is None
            or now - self.target_received_at
               > self.target_timeout
        ):
            self.get_logger().error(
                "Target feedback stale; stopping"
            )
            self.stop()
            return

        # Read current end-effector position.
        try:
            transform = self.tf_buffer.lookup_transform(
                "link_base", "link_eef", Time()
            )
        except TransformException as exc:
            self.get_logger().error(
                f"End-effector TF unavailable: {exc}"
            )
            self.stop()
            return

        # Verify TF freshness using ROS simulation time.
        tf_stamp = Time.from_msg(transform.header.stamp)
        tf_age = (
            self.get_clock().now() - tf_stamp
        ).nanoseconds / 1e9

        if tf_age < -0.05 or tf_age > 0.2:
            self.get_logger().error(
                f"End-effector TF stale: age={tf_age:.3f}s"
            )
            self.stop()
            return

        p = transform.transform.translation

        ee = (p.x, p.y, p.z)

        # Position error in link_base.
        error = [
            self.target[i] - ee[i]
            for i in range(3)
        ]

        distance = math.sqrt(
            sum(e * e for e in error)
        )

        # Guard against an unexpectedly distant target.
        if not self.initial_error_checked:
            if distance > self.max_initial_error:
                self.get_logger().error(
                    f"Initial error {distance:.3f} m "
                    "exceeds allowed threshold"
                )
                self.stop()
                return

            self.initial_error_checked = True

        # Proportional Cartesian velocity.
        velocity = [
            self.kp * e
            for e in error
        ]

        speed = math.sqrt(
            sum(v * v for v in velocity)
        )

        if speed > self.max_speed:
            scale = self.max_speed / speed
            velocity = [v * scale for v in velocity]

        self.publish_velocity(*velocity)

        if now - self.last_log_at >= 1.0:
            self.get_logger().info(
                f"target={tuple(round(x, 3) for x in self.target)} "
                f"EE={tuple(round(x, 3) for x in ee)} "
                f"error={distance:.3f} m "
                f"velocity={tuple(round(v, 3) for v in velocity)}"
            )
            self.last_log_at = now


    def stop(self):

        if self.done:
            return

        self.done = True

        self.get_logger().info("Stopping controller...")

        if self.enable_motion:
            # Send zero-velocity commands at 20 Hz for 0.5 seconds.
            for _ in range(10):
                self.publish_velocity(0.0, 0.0, 0.0)
                time.sleep(0.05)

            self.get_logger().info(
                "Zero-velocity commands sent"
            )

        self.timer.cancel()


def main():

    rclpy.init()
    node = MovingBlockServo()

    try:
        if node.enable_motion:
            node.enable_twist_mode()

        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)

    except KeyboardInterrupt:
        pass

    except Exception as exc:
        node.get_logger().error(str(exc))

    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
