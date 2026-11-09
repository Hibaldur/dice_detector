"""Dice pick-and-place loop for the reBot Arm B601-DM.

Startup:  move to the default position, open the gripper.
Loop (forever):
    1. wait for a fresh, stable die detection (taken while the arm is at the default position)
    2. pick it up (move above it, straight down, close gripper, straight up)
    3. even value -> even drop zone, odd value -> odd drop zone; open gripper
    4. return to the default position
If a step fails (or the gripper misses the die) the loop just carries on.
"""

# =============================================================================
#  SPEED SETTING - change this to make the arm faster/slower (0.05 .. 1.0)
#  1.0 = full speed of the MoveIt joint limits. Can also be overridden at launch:
#  ros2 launch dice_pick_place pick_place.launch.py speed:=0.5
# =============================================================================
SPEED = 0.30
# =============================================================================

import math
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time

from control_msgs.action import GripperCommand
from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (BoundingVolume, Constraints, JointConstraint, MoveItErrorCodes,
                             OrientationConstraint, PositionConstraint)
from moveit_msgs.srv import GetCartesianPath
from shape_msgs.msg import SolidPrimitive

from dice_detector_msgs.msg import DiceDetection
from dice_pick_place.logic import (grasp_yaw_candidates, in_box, rpy_to_quaternion,
                                   usable_detection, zone_for_value)

POSITION_NAMES = ("default", "drop_even", "drop_odd")


class StepFailed(Exception):
    pass


def make_pose(x, y, z, roll, pitch, yaw):
    q = rpy_to_quaternion(roll, pitch, yaw)
    return Pose(position=Point(x=float(x), y=float(y), z=float(z)),
                orientation=Quaternion(x=q[0], y=q[1], z=q[2], w=q[3]))


class DicePickPlace(Node):

    def __init__(self):
        super().__init__("dice_pick_place")
        cb = ReentrantCallbackGroup()

        P = self.declare_parameter
        P("speed", SPEED)
        P("positions_configured", False)
        # MoveIt / robot names (Seeed reBotArmController_ROS2 defaults)
        P("planning_group", "arm")
        P("tcp_link", "gripper_tcp")
        P("base_frame", "base_link")
        P("joint_names", ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"])
        P("move_group_action", "/move_action")
        P("execute_action", "/execute_trajectory")
        P("cartesian_service", "/compute_cartesian_path")
        P("planning_time_s", 5.0)
        P("planning_attempts", 5)
        # Gripper (control_msgs/GripperCommand on the reBot driver)
        P("gripper_action", "/rebotarm/gripper/command")
        P("gripper_open_position", -5.0)
        P("gripper_closed_position", 0.0)
        P("gripper_max_effort", 10.0)
        P("gripper_timeout_s", 4.0)
        P("gripper_settle_s", 0.5)
        # Static positions: type "joints" (6 joint angles, rad) or "pose" (x y z roll pitch yaw
        # in base_frame, metres/rad). PLACEHOLDERS - replace with your own values.
        for name in POSITION_NAMES:
            P(f"{name}.type", "joints")
            P(f"{name}.joints", [0.0, -0.75, -0.55, 0.0, 0.0, 0.0])
            P(f"{name}.pose", [0.25, 0.0, 0.15, 0.0, 1.57, 0.0])
        # Grasp
        P("detection_topic", "/dice_detector/detection")
        P("grasp_rpy", [0.0, 1.57, 0.0])     # gripper pointing down (Seeed demo convention)
        P("approach_height_m", 0.08)         # pre-grasp height above the die centre
        P("grasp_z_offset_m", 0.0)           # tcp height relative to the die centre when gripping
        P("min_tcp_z_m", 0.005)              # never send the tcp below this z (table safety)
        P("pick_area_min", [0.08, -0.40, -0.05])
        P("pick_area_max", [0.55, 0.40, 0.15])
        P("min_confidence", 0.5)
        P("settle_time_s", 1.0)              # wait after reaching default before trusting detections
        P("detection_timeout_s", 0.0)        # 0 = wait forever for a die
        P("retry_delay_s", 2.0)

        self._lock = threading.Lock()
        self._latest = None
        self.create_subscription(DiceDetection, self.pstr("detection_topic"), self._on_det, 10,
                                 callback_group=cb)

        self.move_client = ActionClient(self, MoveGroup, self.pstr("move_group_action"),
                                        callback_group=cb)
        self.exec_client = ActionClient(self, ExecuteTrajectory, self.pstr("execute_action"),
                                        callback_group=cb)
        self.cart_client = self.create_client(GetCartesianPath, self.pstr("cartesian_service"),
                                              callback_group=cb)
        self.gripper_client = ActionClient(self, GripperCommand, self.pstr("gripper_action"),
                                           callback_group=cb)

    # ------------------------------------------------------------------ params
    def p(self, name):
        return self.get_parameter(name).value

    def pstr(self, name):
        return str(self.p(name))

    def speed(self):
        return min(1.0, max(0.01, float(self.p("speed"))))

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def _wait(future, timeout_s):
        ev = threading.Event()
        future.add_done_callback(lambda _f: ev.set())
        if not ev.wait(timeout_s):
            return None
        return future.result()

    def _send_action(self, client, goal, name, timeout_s):
        if not client.wait_for_server(timeout_sec=5.0):
            raise StepFailed(f"{name}: action server '{getattr(client, '_action_name', '?')}' not available")
        handle = self._wait(client.send_goal_async(goal), 10.0)
        if handle is None or not handle.accepted:
            raise StepFailed(f"{name}: goal rejected")
        res = self._wait(handle.get_result_async(), timeout_s)
        if res is None:
            handle.cancel_goal_async()
            raise StepFailed(f"{name}: timed out")
        return res.result

    # ------------------------------------------------------------------ motion
    def _plan_and_move(self, constraints, what):
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name = self.pstr("planning_group")
        r.num_planning_attempts = int(self.p("planning_attempts"))
        r.allowed_planning_time = float(self.p("planning_time_s"))
        r.max_velocity_scaling_factor = self.speed()
        r.max_acceleration_scaling_factor = self.speed()
        r.start_state.is_diff = True
        r.goal_constraints = [constraints]
        goal.planning_options.plan_only = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        result = self._send_action(self.move_client, goal, what, 120.0)
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise StepFailed(f"{what}: MoveIt error code {result.error_code.val}")

    def move_joints(self, joints, what):
        names = list(self.p("joint_names"))
        if len(joints) != len(names):
            raise StepFailed(f"{what}: expected {len(names)} joint values, got {len(joints)}")
        c = Constraints(name=what)
        for n, v in zip(names, joints):
            c.joint_constraints.append(JointConstraint(
                joint_name=n, position=float(v), tolerance_above=0.005, tolerance_below=0.005,
                weight=1.0))
        self._plan_and_move(c, what)

    def move_pose(self, pose, what):
        frame, link = self.pstr("base_frame"), self.pstr("tcp_link")
        c = Constraints(name=what)
        pc = PositionConstraint(link_name=link, weight=1.0)
        pc.header.frame_id = frame
        pc.constraint_region = BoundingVolume(
            primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.003])],
            primitive_poses=[Pose(position=pose.position, orientation=Quaternion(w=1.0))])
        oc = OrientationConstraint(link_name=link, orientation=pose.orientation, weight=1.0,
                                   absolute_x_axis_tolerance=0.03,
                                   absolute_y_axis_tolerance=0.03,
                                   absolute_z_axis_tolerance=0.03)
        oc.header.frame_id = frame
        c.position_constraints.append(pc)
        c.orientation_constraints.append(oc)
        self._plan_and_move(c, what)

    def move_straight(self, pose, what):
        """Straight-line (Cartesian) move of the tcp to `pose`."""
        if not self.cart_client.wait_for_service(timeout_sec=5.0):
            raise StepFailed(f"{what}: cartesian path service not available")
        req = GetCartesianPath.Request()
        req.header.frame_id = self.pstr("base_frame")
        req.start_state.is_diff = True
        req.group_name = self.pstr("planning_group")
        req.link_name = self.pstr("tcp_link")
        req.waypoints = [pose]
        req.max_step = 0.005
        req.avoid_collisions = True
        if hasattr(req, "jump_threshold"):
            req.jump_threshold = 0.0
        if hasattr(req, "max_velocity_scaling_factor"):
            req.max_velocity_scaling_factor = self.speed()
            req.max_acceleration_scaling_factor = self.speed()
        res = self._wait(self.cart_client.call_async(req), 15.0)
        if res is None:
            raise StepFailed(f"{what}: cartesian planning timed out")
        if res.fraction < 0.98:
            raise StepFailed(f"{what}: only {res.fraction * 100:.0f}% of straight path feasible")
        goal = ExecuteTrajectory.Goal(trajectory=res.solution)
        result = self._send_action(self.exec_client, goal, what, 60.0)
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise StepFailed(f"{what}: execution error code {result.error_code.val}")

    def move_to_named(self, name):
        kind = self.pstr(f"{name}.type").lower()
        if kind == "joints":
            self.move_joints(list(self.p(f"{name}.joints")), f"move to {name}")
        elif kind == "pose":
            v = list(self.p(f"{name}.pose"))
            if len(v) != 6:
                raise StepFailed(f"{name}.pose needs 6 values [x y z roll pitch yaw]")
            self.move_pose(make_pose(*v), f"move to {name}")
        else:
            raise StepFailed(f"{name}.type must be 'joints' or 'pose', not '{kind}'")

    # ------------------------------------------------------------------ gripper
    def gripper(self, open_):
        goal = GripperCommand.Goal()
        goal.command.position = float(self.p("gripper_open_position" if open_ else
                                             "gripper_closed_position"))
        goal.command.max_effort = float(self.p("gripper_max_effort"))
        what = "open gripper" if open_ else "close gripper"
        try:
            # A gripper closing on a die usually stalls, so a timeout is not an error here.
            self._send_action(self.gripper_client, goal, what, float(self.p("gripper_timeout_s")))
        except StepFailed as e:
            if "timed out" not in str(e):
                raise
            self.get_logger().info(f"{what}: no result before timeout (stalled on object?)")
        time.sleep(float(self.p("gripper_settle_s")))

    # ------------------------------------------------------------------ detection
    def _on_det(self, msg):
        with self._lock:
            self._latest = msg

    def wait_for_die(self, not_before):
        timeout = float(self.p("detection_timeout_s"))
        start = time.monotonic()
        last_reason = None
        self.get_logger().info("Waiting for a die...")
        while rclpy.ok():
            with self._lock:
                msg = self._latest
            if msg is not None and Time.from_msg(msg.header.stamp) >= not_before:
                ok, reason = usable_detection(msg, self.pstr("base_frame"),
                                              float(self.p("min_confidence")))
                if ok:
                    pos = msg.pose.position
                    if in_box((pos.x, pos.y, pos.z), self.p("pick_area_min"),
                              self.p("pick_area_max")):
                        return msg
                    reason = (f"die at ({pos.x:.3f}, {pos.y:.3f}, {pos.z:.3f}) is outside "
                              "the pick area")
                if reason != last_reason:
                    self.get_logger().info(f"  ...{reason}")
                    last_reason = reason
            if timeout > 0 and time.monotonic() - start > timeout:
                return None
            time.sleep(0.05)
        return None

    # ------------------------------------------------------------------ pick & place
    def pick(self, det):
        base_rpy = list(self.p("grasp_rpy"))
        c = det.pose.position
        grasp_z = max(c.z + float(self.p("grasp_z_offset_m")), float(self.p("min_tcp_z_m")))
        above_z = max(c.z + float(self.p("approach_height_m")), grasp_z + 0.02)

        # Try the 90-degree-equivalent wrist angles until one is reachable.
        errors = []
        for yaw in grasp_yaw_candidates(det.yaw, base_rpy[2]):
            above = make_pose(c.x, c.y, above_z, base_rpy[0], base_rpy[1], yaw)
            try:
                self.move_pose(above, "move above die")
                break
            except StepFailed as e:
                errors.append(f"yaw {math.degrees(yaw):.0f}deg: {e}")
        else:
            raise StepFailed("no reachable pre-grasp pose: " + "; ".join(errors))

        grasp = make_pose(c.x, c.y, grasp_z, base_rpy[0], base_rpy[1], yaw)
        self.move_straight(grasp, "descend to die")
        self.gripper(open_=False)
        self.move_straight(above, "lift die")

    def run(self):
        log = self.get_logger()
        if not self.p("positions_configured"):
            log.error("The default / drop zone positions are still PLACEHOLDERS. Set them in "
                      "config/pick_place.yaml and set positions_configured: true. Not moving.")
            return
        log.info(f"Starting dice pick & place, speed = {self.speed() * 100:.0f}%")

        # Startup: default position + open gripper (retry until it works).
        while rclpy.ok():
            try:
                self.move_to_named("default")
                self.gripper(open_=True)
                break
            except StepFailed as e:
                log.error(f"Startup failed: {e} - retrying")
                time.sleep(float(self.p("retry_delay_s")))

        cycle = 0
        while rclpy.ok():
            ready_at = self.get_clock().now() + Duration(seconds=float(self.p("settle_time_s")))
            det = self.wait_for_die(ready_at)
            if det is None:
                continue
            cycle += 1
            zone = zone_for_value(det.value)
            p = det.pose.position
            log.info(f"[{cycle}] die value {det.value} ({zone}) at "
                     f"({p.x:.3f}, {p.y:.3f}, {p.z:.3f}), yaw {math.degrees(det.yaw):.0f}deg")
            try:
                self.pick(det)
                self.move_to_named(f"drop_{zone}")
                self.gripper(open_=True)
                log.info(f"[{cycle}] placed in {zone} zone")
            except StepFailed as e:
                log.error(f"[{cycle}] {e} - aborting this cycle")
                try:
                    self.gripper(open_=True)
                except StepFailed as e2:
                    log.error(f"[{cycle}] {e2}")
            # Back to default (keep trying - the next detection needs the camera there).
            while rclpy.ok():
                try:
                    self.move_to_named("default")
                    break
                except StepFailed as e:
                    log.error(f"Return to default failed: {e} - retrying")
                    time.sleep(float(self.p("retry_delay_s")))


def main(args=None):
    rclpy.init(args=args)
    node = DicePickPlace()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
