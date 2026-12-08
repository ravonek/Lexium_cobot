"""ROS 2 node wrapping JakaClient.

Publishes:
  /joint_states            sensor_msgs/JointState     (rad)
  ~/tcp_pose               geometry_msgs/PoseStamped  TCP in base_frame (m, quaternion)
  ~/status                 agro_msgs/RobotStatus      e-stop / protective stop / in_position ...;
                                                      connected=false while the controller is unreachable
  TF                       base_frame -> tcp_frame    (same data as ~/tcp_pose)
Subscribes:
  ~/joint_command          std_msgs/Float64MultiArray 6 absolute joint angles (rad), fire-and-forget
Services:
  ~/move_joints            agro_msgs/MoveJoints  joint move, optional wait for completion
  ~/move_pose              agro_msgs/MovePose    TCP to a pose in any TF frame (linear = moveL,
                                                 else IK + joint_move); checked with IK first
  ~/power_on ~/enable ~/disable ~/stop           std_srvs/Trigger
Parameters:
  robot_ip, rate (Hz), base_frame, tcp_frame,
  joint_speed (deg/s), joint_accel (deg/s^2)          defaults for joint moves
  linear_speed (mm/s), linear_accel (mm/s^2)          defaults for moveL
  max_joint_speed (deg/s), max_linear_speed (mm/s)    hard caps for every request

All motion goes out with relFlag=0 (absolute); relative requests are converted in the node.
"""
import math
import signal
import threading
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseStamped, TransformStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger
import tf2_geometry_msgs  # noqa: F401  registers PoseStamped for tf_buffer.transform
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from agro_msgs.msg import RobotStatus
from agro_msgs.srv import MoveJoints, MovePose
from jaka_ros.jaka_client import JakaClient
from jaka_ros.transforms import jaka_to_ros, ros_to_jaka

JOINT_NAMES = [f"joint_{i}" for i in range(1, 7)]
JOINT_TOL_DEG = 0.1   # "arrived" tolerance for joint moves
POS_TOL_MM = 1.0      # "arrived" tolerance for Cartesian moves (position)
ROT_TOL_DEG = 0.5     # ... and orientation



def _check_domain():
    """Domain 0 is the rover's (chassis, /odom, /cmd_vel): never join it by accident."""
    import os
    import sys
    if os.environ.get("ROS_DOMAIN_ID", "") in ("", "0") and os.environ.get("AGRO_ALLOW_DOMAIN0") != "1":
        sys.exit("ROS_DOMAIN_ID is not set (= domain 0, the rover's). Run: source ~/diploma/env.sh")

def angle_diff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


class JakaNode(Node):
    def __init__(self):
        super().__init__("jaka")
        p = self.declare_parameter
        p("robot_ip", "10.5.5.100")
        p("rate", 10.0)
        p("base_frame", "jaka_base")
        p("tcp_frame", "jaka_tcp")
        p("joint_speed", 10.0)
        p("joint_accel", 20.0)
        p("linear_speed", 30.0)
        p("linear_accel", 100.0)
        p("max_joint_speed", 30.0)
        p("max_linear_speed", 150.0)
        self.base_frame = self.get_parameter("base_frame").value
        self.tcp_frame = self.get_parameter("tcp_frame").value

        self.robot = None
        self.lock = threading.Lock()   # one request/response at a time on the cmd socket
        self.stop_event = threading.Event()
        self.joints_deg = None         # last polled state
        self.tcp = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_pub = TransformBroadcaster(self)
        self.js_pub = self.create_publisher(JointState, "joint_states", 10)
        self.tcp_pub = self.create_publisher(PoseStamped, "~/tcp_pose", 10)
        self.status_pub = self.create_publisher(RobotStatus, "~/status", 10)

        motion = ReentrantCallbackGroup()   # move services block while waiting -> run in parallel
        self.create_subscription(Float64MultiArray, "~/joint_command", self.on_joint_command, 10)
        self.create_service(MoveJoints, "~/move_joints", self.on_move_joints, callback_group=motion)
        self.create_service(MovePose, "~/move_pose", self.on_move_pose, callback_group=motion)
        for name in ("power_on", "enable", "disable", "stop"):
            self.create_service(Trigger, f"~/{name}", self._make_trigger(name), callback_group=motion)

        self.create_timer(1.0 / self.get_parameter("rate").value, self.poll,
                          callback_group=MutuallyExclusiveCallbackGroup())

    # --- connection ---
    def _ensure_connected(self):
        if self.robot is not None:
            return True
        ip = self.get_parameter("robot_ip").value
        try:
            self.robot = JakaClient(ip, timeout=2.0)
            self.get_logger().info(f"connected to JAKA at {ip}")
            return True
        except OSError as e:
            self.get_logger().warn(f"cannot connect to {ip}: {e}", throttle_duration_sec=5.0)
            return False

    def _drop(self, err):
        self.get_logger().error(f"robot connection lost: {err}")
        try:
            self.robot.close()
        except Exception:
            pass
        self.robot = None

    def call(self, method, *args, **kw):
        """Run a JakaClient method under the socket lock.
        Raises RuntimeError (controller refused / not connected) or ConnectionError."""
        with self.lock:
            if not self._ensure_connected():
                raise ConnectionError("not connected to the robot")
            try:
                return getattr(self.robot, method)(*args, **kw)
            except (OSError, ConnectionError, ValueError) as e:
                self._drop(e)
                raise ConnectionError(f"connection error: {e}") from e

    def _fresh(self, what):
        """Current joints/tcp read from the robot now (poll data can be up to 1/rate old)."""
        try:
            return self.call(what)
        except (RuntimeError, ConnectionError):
            return self.joints_deg if what == "joints" else self.tcp

    # --- periodic state ---
    def poll(self):
        try:
            joints = self.call("joints")
            tcp = self.call("tcp")
            robot = self.robot         # may be dropped by another thread meanwhile
            if robot is None:
                raise ConnectionError("not connected to the robot")
            st = robot.status()        # separate socket (port 10000), no lock needed
        except (ConnectionError, OSError, ValueError) as e:
            self.get_logger().warn(f"poll: {e}", throttle_duration_sec=5.0)
            self.status_pub.publish(RobotStatus(connected=False))
            return
        except RuntimeError as e:
            self.get_logger().warn(str(e), throttle_duration_sec=5.0)
            self.status_pub.publish(RobotStatus(connected=False, error_msg=str(e)))
            return
        self.joints_deg, self.tcp = joints, tcp

        now = self.get_clock().now().to_msg()
        rs = RobotStatus(connected=True, error_msg=str(st.get("error_msg", "")),
                         joint_positions=[math.radians(a) for a in joints])
        rs.header.stamp = now
        for f in ("powered_on", "enabled", "in_position", "emergency_stop", "protective_stop", "collision_stop"):
            setattr(rs, f, bool(st.get(f, False)))
        rs.in_position = rs.in_position and not st.get("paused", False)
        self.status_pub.publish(rs)
        js = JointState()
        js.header.stamp = now
        js.name = JOINT_NAMES
        js.position = [math.radians(a) for a in joints]
        self.js_pub.publish(js)

        ps = PoseStamped()
        ps.header.stamp, ps.header.frame_id = now, self.base_frame
        ps.pose = self._pose(tcp)
        self.tcp_pub.publish(ps)

        tf = TransformStamped()
        tf.header = ps.header
        tf.child_frame_id = self.tcp_frame
        tf.transform.translation.x = ps.pose.position.x
        tf.transform.translation.y = ps.pose.position.y
        tf.transform.translation.z = ps.pose.position.z
        tf.transform.rotation = ps.pose.orientation
        self.tf_pub.sendTransform(tf)

    @staticmethod
    def _pose(cart):
        (x, y, z), (qx, qy, qz, qw) = jaka_to_ros(cart)
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = qx, qy, qz, qw
        return pose

    # --- waiting for the end of a motion ---
    def wait_done(self, arrived, est_time):
        """Poll the status stream (port 10000: joint_position deg, cartesian_position mm/deg)
        until the robot is in position and arrived(status) is true. -> (success, message)"""
        deadline = time.monotonic() + est_time * 2.0 + 5.0
        time.sleep(0.3)  # in_position is still true right after the command
        idle_off_target = 0
        while time.monotonic() < deadline:
            if self.stop_event.is_set():
                return False, "stopped by ~/stop"
            robot = self.robot
            if robot is None:
                return False, "not connected"
            try:
                st = robot.status()  # separate socket, no lock needed
            except (OSError, ConnectionError, ValueError) as e:
                return False, f"status read failed: {e}"
            for flag in ("protective_stop", "emergency_stop", "collision_stop"):
                if st.get(flag):
                    return False, f"{flag}: {st.get('error_msg', '')}"
            if st.get("in_position") and not st.get("paused"):
                if arrived(st):
                    return True, "done"
                # standing still away from the target for ~1 s: the controller dropped the motion
                idle_off_target += 1
                if idle_off_target >= 10:
                    return False, "robot stopped before reaching the target"
            else:
                idle_off_target = 0
            time.sleep(0.1)
        return False, "timeout"

    # --- joint moves ---
    def _clamp(self, value, default_param, max_param):
        v = value if value > 0 else self.get_parameter(default_param).value
        return min(v, self.get_parameter(max_param).value)

    def move_joints_deg(self, target, speed, accel, wait):
        self.stop_event.clear()
        current = self.call("joints")
        self.call("joint_move", target, speed=speed, accel=accel)
        self.get_logger().info(f"joint_move -> {[round(d, 2) for d in target]} deg @ {speed:.1f} deg/s")
        if not wait:
            return True, "sent"
        est = max(abs(angle_diff(t, c)) for t, c in zip(target, current)) / speed + speed / accel
        return self.wait_done(
            lambda st: all(abs(angle_diff(a, t)) < JOINT_TOL_DEG
                           for a, t in zip(st["joint_position"], target)), est)

    def on_move_joints(self, req, res):
        try:
            if len(req.positions) != 6:
                raise ValueError(f"need 6 joint values, got {len(req.positions)}")
            target = [math.degrees(a) for a in req.positions]
            if req.relative:
                target = [c + d for c, d in zip(self.call("joints"), target)]
            speed = self._clamp(math.degrees(req.speed), "joint_speed", "max_joint_speed")
            accel = math.degrees(req.accel) if req.accel > 0 else self.get_parameter("joint_accel").value
            res.success, res.message = self.move_joints_deg(target, speed, accel, req.wait)
        except (RuntimeError, ConnectionError, ValueError) as e:
            res.success, res.message = False, str(e)
        res.positions = [math.radians(a) for a in (self._fresh("joints") or [])]
        if not res.success:
            self.get_logger().error(f"move_joints: {res.message}")
        return res

    def on_joint_command(self, msg):
        if len(msg.data) != 6:
            self.get_logger().error(f"joint_command needs 6 values, got {len(msg.data)}")
            return
        try:
            speed = min(self.get_parameter("joint_speed").value, self.get_parameter("max_joint_speed").value)
            self.move_joints_deg([math.degrees(a) for a in msg.data], speed,
                                 self.get_parameter("joint_accel").value, wait=False)
        except (RuntimeError, ConnectionError) as e:
            self.get_logger().error(f"joint_command: {e}")

    # --- Cartesian moves ---
    def on_move_pose(self, req, res):
        try:
            target = req.target
            if target.header.frame_id and target.header.frame_id != self.base_frame:
                try:
                    target = self.tf_buffer.transform(target, self.base_frame, timeout=Duration(seconds=1.0))
                except TransformException as e:
                    raise ValueError(f"cannot transform {target.header.frame_id} -> {self.base_frame}: {e}")
            p, q = target.pose.position, target.pose.orientation
            cart = ros_to_jaka((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))

            # reachability check before anything moves
            current_j = self.call("joints")
            try:
                ik = self.call("kine_inverse", cart, current_j)
            except RuntimeError:
                raise ValueError(f"pose unreachable: {[round(v, 1) for v in cart]} (mm, deg)")

            self.stop_event.clear()
            if req.linear:
                speed = self._clamp(req.speed * 1000.0, "linear_speed", "max_linear_speed")
                accel = req.accel * 1000.0 if req.accel > 0 else self.get_parameter("linear_accel").value
                start = self.call("tcp")
                self.call("linear_move", cart, speed=speed, accel=accel)
                self.get_logger().info(f"moveL -> {[round(v, 1) for v in cart]} @ {speed:.0f} mm/s")
                if req.wait:
                    est = math.dist(start[:3], cart[:3]) / speed + speed / accel
                    res.success, res.message = self.wait_done(lambda st: self._at_pose(st, cart), est)
                else:
                    res.success, res.message = True, "sent"
            else:
                speed = self._clamp(math.degrees(req.speed), "joint_speed", "max_joint_speed")
                accel = math.degrees(req.accel) if req.accel > 0 else self.get_parameter("joint_accel").value
                res.success, res.message = self.move_joints_deg(ik, speed, accel, req.wait)
        except (RuntimeError, ConnectionError, ValueError) as e:
            res.success, res.message = False, str(e)
        tcp = self._fresh("tcp")
        if tcp:
            res.pose = self._pose(tcp)
        if not res.success:
            self.get_logger().error(f"move_pose: {res.message}")
        return res

    @staticmethod
    def _at_pose(st, cart):
        actual = st["cartesian_position"]
        return (math.dist(actual[:3], cart[:3]) < POS_TOL_MM and
                all(abs(angle_diff(a, c)) < ROT_TOL_DEG for a, c in zip(actual[3:6], cart[3:6])))

    # --- simple triggers ---
    def _make_trigger(self, method):
        def cb(_req, res):
            if method == "stop":
                self.stop_event.set()
            try:
                res.message = str(self.call(method))
                res.success = True
            except (RuntimeError, ConnectionError) as e:
                res.success, res.message = False, str(e)
            return res
        return cb

    def destroy_node(self):
        if self.robot is not None:
            self.robot.close()
        super().destroy_node()


def main():
    _check_domain()
    rclpy.init()
    node = JakaNode()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # 2nd Ctrl+C from ros2 launch must not break cleanup
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
