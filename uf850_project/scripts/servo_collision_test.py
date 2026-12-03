import time
import rclpy
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose

rclpy.init()
node = rclpy.create_node('servo_collision_test')
pub = node.create_publisher(
    CollisionObject, '/collision_object', 10
)

msg = CollisionObject()
msg.header.frame_id = 'link_base'
msg.id = 'servo_collision_test_box'

box = SolidPrimitive()
box.type = SolidPrimitive.BOX
box.dimensions = [0.30, 0.30, 0.30]

pose = Pose()
pose.position.x = 0.485
pose.position.y = -0.003
pose.position.z = 0.242
pose.orientation.w = 1.0

msg.primitives.append(box)
msg.primitive_poses.append(pose)

try:
    msg.operation = CollisionObject.ADD

    for _ in range(3):
        pub.publish(msg)
        time.sleep(0.2)

    print("Test obstacle added for 5 seconds")
    time.sleep(5)

finally:
    msg.operation = CollisionObject.REMOVE
    msg.primitives.clear()
    msg.primitive_poses.clear()

    for _ in range(3):
        pub.publish(msg)
        time.sleep(0.2)

    print("Test obstacle removal messages sent")
    node.destroy_node()
    rclpy.shutdown()
