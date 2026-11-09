"""ROS 2 node: detect a single die with the wrist RealSense and publish value + pose.

Subscribes (synchronised):
  color_topic       sensor_msgs/Image       (rgb8/bgr8)
  depth_topic       sensor_msgs/Image       depth ALIGNED to color (16UC1 mm or 32FC1 m)
  camera_info_topic sensor_msgs/CameraInfo  intrinsics of the color camera

Publishes:
  ~/detection    dice_detector_msgs/DiceDetection   every processed frame
  ~/pose         geometry_msgs/PoseStamped          die centre in base frame (when detected)
  ~/marker       visualization_msgs/Marker          cube for RViz
  ~/debug_image  sensor_msgs/Image                  annotated color image
  ~/debug_mask   sensor_msgs/Image                  red mask (R) + pip mask (G), for tuning

All `vision.*` parameters are re-read every frame, so they can be tuned live with
`ros2 param set /dice_detector vision.pip_v_min 170` while watching ~/debug_image.
"""

from collections import deque
from dataclasses import fields
import math

import cv2
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rcl_interfaces.msg import ParameterDescriptor

from cv_bridge import CvBridge
import message_filters
from geometry_msgs.msg import PointStamped, PoseStamped, Quaternion
from sensor_msgs.msg import CameraInfo, Image
from visualization_msgs.msg import Marker

import tf2_ros
import tf2_geometry_msgs  # noqa: F401  (registers geometry_msgs types with tf2)
from tf2_geometry_msgs import do_transform_point

from dice_detector_msgs.msg import DiceDetection
from dice_detector.dice_vision import VisionParams, annotate, debug_masks, detect_die


def yaw_to_quaternion(yaw):
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def wrap_quarter(angle):
    """Wrap to [-pi/4, pi/4): a die looks the same every 90 degrees."""
    return (angle + math.pi / 4.0) % (math.pi / 2.0) - math.pi / 4.0


class DiceDetectorNode(Node):

    def __init__(self):
        super().__init__("dice_detector")

        self.declare_parameter("color_topic", "/camera/camera/color/image_raw")
        self.declare_parameter("depth_topic", "/camera/camera/aligned_depth_to_color/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera/color/camera_info")
        self.declare_parameter("base_frame", "base_link")
        # Empty = use the frame_id from the image header (recommended).
        self.declare_parameter("camera_frame", "")
        self.declare_parameter("die_size_m", 0.016)   # nominal edge length, used for centre offset
        self.declare_parameter("depth_min_m", 0.07)
        self.declare_parameter("depth_max_m", 1.5)
        self.declare_parameter("stable_frames", 5)
        self.declare_parameter("sync_slop_s", 0.05)
        self.declare_parameter("tf_timeout_s", 0.1)
        self.declare_parameter("publish_debug", True)

        dyn = ParameterDescriptor(dynamic_typing=True)
        defaults = VisionParams()
        for f in fields(VisionParams):
            self.declare_parameter(f"vision.{f.name}", getattr(defaults, f.name), dyn)

        self.bridge = CvBridge()
        self.camera_info = None
        self.history = deque(maxlen=max(1, self.get_parameter("stable_frames").value))

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.pub_det = self.create_publisher(DiceDetection, "~/detection", 10)
        self.pub_pose = self.create_publisher(PoseStamped, "~/pose", 10)
        self.pub_marker = self.create_publisher(Marker, "~/marker", 10)
        self.pub_debug = self.create_publisher(Image, "~/debug_image", 1)
        self.pub_mask = self.create_publisher(Image, "~/debug_mask", 1)

        self.create_subscription(CameraInfo, self.get_parameter("camera_info_topic").value,
                                 self._on_info, qos_profile_sensor_data)
        sub_c = message_filters.Subscriber(self, Image, self.get_parameter("color_topic").value,
                                           qos_profile=qos_profile_sensor_data)
        sub_d = message_filters.Subscriber(self, Image, self.get_parameter("depth_topic").value,
                                           qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [sub_c, sub_d], queue_size=10, slop=float(self.get_parameter("sync_slop_s").value))
        self.sync.registerCallback(self._on_images)

        self.get_logger().info(
            f"dice_detector up: color={self.get_parameter('color_topic').value} "
            f"depth={self.get_parameter('depth_topic').value} "
            f"base_frame={self.get_parameter('base_frame').value}")

    # ------------------------------------------------------------------ callbacks
    def _on_info(self, msg: CameraInfo):
        self.camera_info = msg

    def _vision_params(self):
        d = {f.name: self.get_parameter(f"vision.{f.name}").value for f in fields(VisionParams)}
        return VisionParams.from_dict(d)

    def _on_images(self, color_msg: Image, depth_msg: Image):
        if self.camera_info is None:
            self.get_logger().warn("Waiting for camera_info...", throttle_duration_sec=5.0)
            return

        try:
            bgr = self.bridge.imgmsg_to_cv2(color_msg, "bgr8")
            depth = self.bridge.imgmsg_to_cv2(depth_msg, "passthrough")
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"cv_bridge: {e}", throttle_duration_sec=5.0)
            return

        depth_m = depth.astype(np.float32)
        if depth.dtype == np.uint16:
            depth_m *= 0.001
        if depth_m.shape[:2] != bgr.shape[:2]:
            self.get_logger().error(
                f"Depth {depth_m.shape[:2]} and color {bgr.shape[:2]} differ - is "
                "align_depth.enable:=true on the realsense node?", throttle_duration_sec=5.0)
            return

        params = self._vision_params()
        det = detect_die(bgr, params)

        base_frame = self.get_parameter("base_frame").value
        cam_frame = self.get_parameter("camera_frame").value or color_msg.header.frame_id

        out = DiceDetection()
        out.header.stamp = color_msg.header.stamp
        out.header.frame_id = base_frame
        out.depth_source = DiceDetection.DEPTH_NONE
        text = []

        if det is None:
            self.history.clear()
        else:
            out.detected = True
            out.value = det.value
            out.confidence = det.confidence
            self.history.append(det.value)
            out.stable = (det.value > 0 and len(self.history) == self.history.maxlen
                          and all(v == det.value for v in self.history))
            text = self._localise(det, depth_m, color_msg, cam_frame, base_frame, out)

        self.pub_det.publish(out)

        if out.detected and out.depth_source != DiceDetection.DEPTH_NONE and out.header.frame_id:
            ps = PoseStamped(header=out.header, pose=out.pose)
            self.pub_pose.publish(ps)
            self._publish_marker(out)

        if self.get_parameter("publish_debug").value:
            if self.pub_debug.get_subscription_count() > 0:
                img = annotate(bgr, det, text + ([f"stable={out.stable}"] if det else []))
                m = self.bridge.cv2_to_imgmsg(img, "bgr8")
                m.header = color_msg.header
                self.pub_debug.publish(m)
            if self.pub_mask.get_subscription_count() > 0:
                m = self.bridge.cv2_to_imgmsg(debug_masks(bgr, params), "bgr8")
                m.header = color_msg.header
                self.pub_mask.publish(m)

    # ------------------------------------------------------------------ geometry
    def _die_depth(self, det, depth_m):
        """Median depth over the top face; falls back to table depth minus die size."""
        dmin = float(self.get_parameter("depth_min_m").value)
        dmax = float(self.get_parameter("depth_max_m").value)
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        inner = cv2.erode(det.die_mask, k)
        vals = depth_m[(inner > 0) & (depth_m > dmin) & (depth_m < dmax)]
        if vals.size >= 10:
            return float(np.median(vals)), DiceDetection.DEPTH_DIE

        # Fallback: ring of table around the die (D435 depth on a small die can be sparse,
        # especially close to the minimum range).
        r = max(5, int(det.side_px * 0.6))
        k2 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
        ring = (cv2.dilate(det.die_mask, k2) > 0) & (det.die_mask == 0)
        vals = depth_m[ring & (depth_m > dmin) & (depth_m < dmax)]
        if vals.size >= 10:
            return (float(np.median(vals)) - float(self.get_parameter("die_size_m").value),
                    DiceDetection.DEPTH_TABLE_FALLBACK)
        return None, DiceDetection.DEPTH_NONE

    def _deproject(self, u, v, z):
        K = self.camera_info.k
        fx, fy, cx, cy = K[0], K[4], K[2], K[5]
        return ((u - cx) * z / fx, (v - cy) * z / fy, z)

    def _lookup(self, base_frame, cam_frame, stamp):
        timeout = Duration(seconds=float(self.get_parameter("tf_timeout_s").value))
        try:
            return self.tf_buffer.lookup_transform(base_frame, cam_frame, Time.from_msg(stamp),
                                                   timeout)
        except tf2_ros.TransformException:
            pass
        try:
            tf = self.tf_buffer.lookup_transform(base_frame, cam_frame, Time())
            self.get_logger().warn("Using latest TF instead of image-stamped TF "
                                   "(arm must be still while detecting)",
                                   throttle_duration_sec=5.0)
            return tf
        except tf2_ros.TransformException as e:
            self.get_logger().error(f"TF {base_frame} <- {cam_frame} failed: {e}",
                                    throttle_duration_sec=5.0)
            return None

    def _localise(self, det, depth_m, color_msg, cam_frame, base_frame, out):
        z, src = self._die_depth(det, depth_m)
        out.depth_source = src
        if z is None:
            return ["no depth"]

        fx = self.camera_info.k[0]
        u, v = det.center_px
        x, y, z = self._deproject(u, v, z)
        out.size = float(det.side_px * z / fx)

        out.pose_camera.header.stamp = color_msg.header.stamp
        out.pose_camera.header.frame_id = cam_frame
        out.pose_camera.pose.position.x, out.pose_camera.pose.position.y = x, y
        out.pose_camera.pose.position.z = z
        out.pose_camera.pose.orientation.w = 1.0

        # A second point along the die edge gives the yaw in the base frame.
        L = det.side_px / 2.0
        u2 = u + L * math.cos(det.angle_rad)
        v2 = v + L * math.sin(det.angle_rad)
        x2, y2, z2 = self._deproject(u2, v2, z)

        tf = self._lookup(base_frame, cam_frame, color_msg.header.stamp)
        if tf is None:
            out.header.frame_id = ""  # pose not available in base frame
            out.depth_source = DiceDetection.DEPTH_NONE
            return [f"cam xyz=({x:.3f},{y:.3f},{z:.3f}) NO TF"]

        def to_base(px, py, pz):
            ps = PointStamped()
            ps.header.frame_id = cam_frame
            ps.point.x, ps.point.y, ps.point.z = px, py, pz
            return do_transform_point(ps, tf).point

        top = to_base(x, y, z)
        edge = to_base(x2, y2, z2)
        yaw = wrap_quarter(math.atan2(edge.y - top.y, edge.x - top.x))

        out.top_face_point = top
        out.yaw = float(yaw)
        out.pose.position.x = top.x
        out.pose.position.y = top.y
        out.pose.position.z = top.z - float(self.get_parameter("die_size_m").value) / 2.0
        out.pose.orientation = yaw_to_quaternion(yaw)

        src_txt = "" if src == DiceDetection.DEPTH_DIE else " (table depth)"
        return [f"base xyz=({top.x:.3f},{top.y:.3f},{top.z:.3f}){src_txt}",
                f"yaw={math.degrees(yaw):.1f}deg size={out.size * 1000:.1f}mm"]

    def _publish_marker(self, out):
        m = Marker()
        m.header = out.header
        m.ns = "dice"
        m.id = 0
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose = out.pose
        s = float(self.get_parameter("die_size_m").value)
        m.scale.x = m.scale.y = m.scale.z = s
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.1, 0.1, 0.8
        m.lifetime = Duration(seconds=0.5).to_msg()
        self.pub_marker.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = DiceDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
