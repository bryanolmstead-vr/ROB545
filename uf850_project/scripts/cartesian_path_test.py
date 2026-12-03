
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetCartesianPath
from moveit_msgs.msg import RobotState
from geometry_msgs.msg import Pose

rclpy.init()
node = Node("uf850_cartesian_path_test")
node.set_parameters([Parameter("use_sim_time", value=True)])

tf_buffer = Buffer()
tf_listener = TransformListener(tf_buffer, node)

joint_data = None

def joint_callback(msg):
    global joint_data
    if all(f"joint{i}" in msg.name for i in range(1, 7)):
        joint_data = msg

sub = node.create_subscription(
    JointState, "/joint_states", joint_callback, 10
)

client = node.create_client(
    GetCartesianPath, "/compute_cartesian_path"
)

try:
    for _ in range(100):
        rclpy.spin_once(node, timeout_sec=0.1)
        if joint_data is not None and tf_buffer.can_transform(
            "link_base", "link_eef", Time()
        ):
            break

    if joint_data is None:
        raise RuntimeError("Joint states unavailable")

    tf = tf_buffer.lookup_transform(
        "link_base", "link_eef", Time()
    )

    if not client.wait_for_service(timeout_sec=5.0):
        raise RuntimeError("Cartesian path service unavailable")

    request = GetCartesianPath.Request()
    request.header.frame_id = "link_base"
    request.group_name = "uf850"
    request.link_name = "link_eef"

    state = RobotState()
    state.joint_state = joint_data
    request.start_state = state

    waypoint = Pose()
    waypoint.position.x = tf.transform.translation.x
    waypoint.position.y = tf.transform.translation.y + 0.01
    waypoint.position.z = tf.transform.translation.z
    waypoint.orientation = tf.transform.rotation

    request.waypoints = [waypoint]
    request.max_step = 0.002
    request.jump_threshold = 2.0
    request.avoid_collisions = True

    print("Planning a 1 cm movement along +Y")
    print("Collision checking enabled")

    future = client.call_async(request)
    rclpy.spin_until_future_complete(
        node, future, timeout_sec=15.0
    )

    if not future.done() or future.result() is None:
        raise RuntimeError("Planning service timed out")

    result = future.result()

    print(f"Path fraction: {result.fraction:.3f}")
    print(f"Error code: {result.error_code.val}")
    print(
        "Trajectory points:",
        len(result.solution.joint_trajectory.points)
    )

    trajectory = result.solution.joint_trajectory

    print("Joint names:", list(trajectory.joint_names))

    if len(trajectory.points) >= 2:
        start = trajectory.points[0].positions
        end = trajectory.points[-1].positions

        print("Joint movement (radians):")
        for name, q0, q1 in zip(
            trajectory.joint_names, start, end
        ):
            print(f"  {name}: {q1 - q0:+.6f}")

except Exception as exc:
    print(f"Test failed: {exc}")

finally:
    node.destroy_node()
    rclpy.shutdown()

