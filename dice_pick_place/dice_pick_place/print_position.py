"""Print the arm's current position in the format used by config/pick_place.yaml.

Jog/teach the arm to the spot you want (e.g. with the driver's teach mode or RViz), then:
  ros2 run dice_pick_place print_position
and paste the printed `joints:` (or `pose:`) line into the YAML.
"""

import math
import sys

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
import tf2_ros


def quat_to_rpy(x, y, z, w):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


class Printer(Node):
    def __init__(self):
        super().__init__("print_position")
        self.declare_parameter("joint_states_topic", "/rebotarm/joint_states")
        self.declare_parameter("joint_names",
                               ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"])
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("tcp_link", "gripper_tcp")
        self.joints = None
        self.create_subscription(JointState,
                                 self.get_parameter("joint_states_topic").value, self._js, 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def _js(self, msg):
        names = self.get_parameter("joint_names").value
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in names):
            self.joints = [pos[n] for n in names]


def main(args=None):
    rclpy.init(args=args)
    node = Printer()
    base = node.get_parameter("base_frame").value
    tcp = node.get_parameter("tcp_link").value
    tf = None
    end = node.get_clock().now() + Duration(seconds=5.0)
    while rclpy.ok() and node.get_clock().now() < end and (node.joints is None or tf is None):
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            tf = node.tf_buffer.lookup_transform(base, tcp, Time())
        except tf2_ros.TransformException:
            pass

    ok = True
    if node.joints is not None:
        print("joints: [" + ", ".join(f"{v:.4f}" for v in node.joints) + "]")
    else:
        ok = False
        print(f"No joint states on {node.get_parameter('joint_states_topic').value}",
              file=sys.stderr)
    if tf is not None:
        t, q = tf.transform.translation, tf.transform.rotation
        r, p, y = quat_to_rpy(q.x, q.y, q.z, q.w)
        print(f"pose:   [{t.x:.4f}, {t.y:.4f}, {t.z:.4f}, {r:.4f}, {p:.4f}, {y:.4f}]"
              f"   # x y z roll pitch yaw of {tcp} in {base}")
    else:
        ok = False
        print(f"No TF {base} -> {tcp}", file=sys.stderr)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
