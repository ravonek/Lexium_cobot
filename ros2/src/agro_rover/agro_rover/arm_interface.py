"""Arm side of the GigaRover contract (domain 50; the rover's arm_domain_bridge.py relays it to domain 0).

Subscribes:
  /arm/command   std_msgs/String   pick | stow | cancel   (format: agro_rover/protocol.py)
  /jaka/status   agro_msgs/RobotStatus   from jaka_node
Publishes:
  /arm/state     std_msgs/String   at state_rate Hz and on every change; ALWAYS carries "stowed"
Uses:
  /jaka/move_joints, /jaka/stop

Rules agreed with the rover team (2026-11-18):
  * stowed = arm in the home/drive pose [0, 90, 90, 90, -90, 0] deg, standing still, no task running,
    fresh status from the controller. Anything unknown -> stowed = false (the rover then does not drive).
  * arm e-stop pressed -> state "failed", reason "e-stop" (the rover stops and shows it).
  * "cancel" (STOP on the rover page) -> the arm stops in place, state "cancelled".
"""
import math
import os
import sys
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from agro_msgs.msg import RobotStatus
from agro_msgs.srv import MoveJoints
from agro_rover.protocol import format_state, parse_command

HOME_DEG = [0.0, 90.0, 90.0, 90.0, -90.0, 0.0]


def angle_diff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def arm_fault(st):
    """RobotStatus -> reason string if the controller reports a stop, else ''."""
    if st.emergency_stop:
        return "e-stop"
    if st.protective_stop:
        return f"protective stop {st.error_msg}".strip()
    if st.collision_stop:
        return f"collision stop {st.error_msg}".strip()
    return ""


def is_stowed(st, home_deg, tol_deg):
    """True only if the status proves the arm stands still in the home pose."""
    if st is None or not st.connected or arm_fault(st) or not st.in_position:
        return False
    if len(st.joint_positions) != len(home_deg):
        return False
    return all(abs(angle_diff(math.degrees(a), h)) <= tol_deg for a, h in zip(st.joint_positions, home_deg))


class Cancelled(Exception):
    pass


class ArmInterface(Node):
    def __init__(self):
        super().__init__("arm_interface")
        p = self.declare_parameter
        p("home_deg", HOME_DEG)
        p("stow_tol_deg", 1.0)        # every joint within this of home -> stowed
        p("status_timeout", 1.0)      # s: older /jaka/status = unknown = not stowed
        p("state_rate", 2.0)          # Hz
        p("stow_speed_deg", 15.0)     # deg/s for the stow move
        p("motion_timeout", 120.0)    # s: a single arm motion must finish within this
        self.home = list(self.get_parameter("home_deg").value)
        self.tol = self.get_parameter("stow_tol_deg").value

        self.lock = threading.Lock()
        self.status = None            # last RobotStatus
        self.status_time = 0.0        # time.monotonic() of it
        self.task = None              # Command running now
        self.cancel = threading.Event()
        self.result = ("idle", "", "")   # (state, reason, id) of the last finished task
        self.last_sent = None

        cb = ReentrantCallbackGroup()
        self.state_pub = self.create_publisher(String, "/arm/state", 10)
        self.create_subscription(String, "/arm/command", self.on_command, 10, callback_group=cb)
        self.create_subscription(RobotStatus, "/jaka/status", self.on_status, 10, callback_group=cb)
        self.move_cli = self.create_client(MoveJoints, "/jaka/move_joints", callback_group=cb)
        self.stop_cli = self.create_client(Trigger, "/jaka/stop", callback_group=cb)
        self.create_timer(1.0 / self.get_parameter("state_rate").value, lambda: self.publish(force=True),
                          callback_group=cb)
        self.get_logger().info("arm_interface ready: /arm/command -> /arm/state")

    # --- state ---
    def fresh_status(self):
        with self.lock:
            st, t = self.status, self.status_time
        if st is None or time.monotonic() - t > self.get_parameter("status_timeout").value:
            return None
        return st

    def current(self):
        """-> (state, stowed, reason, id)"""
        st = self.fresh_status()
        with self.lock:
            task, (rstate, rreason, rid) = self.task, self.result
        stowed = task is None and is_stowed(st, self.home, self.tol)
        cid = task.id if task else rid
        if st is None:
            return "failed", False, "no status from the arm controller", cid
        if not st.connected:
            return "failed", False, f"arm controller not connected {st.error_msg}".strip(), cid
        fault = arm_fault(st)
        if fault:
            return "failed", False, fault, cid
        if task is not None:
            return "busy", False, task.name, cid
        return rstate, stowed, rreason, rid

    def publish(self, force=False):
        state, stowed, reason, cid = self.current()
        key = (state, stowed, reason, cid)
        if not force and key == self.last_sent:
            return
        if key != self.last_sent:
            self.get_logger().info(f"/arm/state: {state} stowed={stowed} {reason} {cid}".rstrip())
        self.last_sent = key
        self.state_pub.publish(String(data=format_state(state, stowed, reason, cid, time.time())))

    # --- inputs ---
    def on_status(self, msg):
        with self.lock:
            self.status, self.status_time = msg, time.monotonic()
            running = self.task is not None
        if running and arm_fault(msg) and not self.cancel.is_set():
            self.get_logger().error(f"arm fault during a task: {arm_fault(msg)}")
            self.cancel.set()
        self.publish()

    def on_command(self, msg):
        try:
            cmd = parse_command(msg.data)
        except ValueError as e:
            self.get_logger().error(f"/arm/command ignored: {e}  ({msg.data!r})")
            return
        self.get_logger().info(f"/arm/command: {cmd.name} {cmd.id}".rstrip())
        if cmd.name == "cancel":
            self.cancel.set()
            self.stop_arm()
            return
        with self.lock:
            if self.task is not None:
                self.get_logger().warn(f"busy with {self.task.name}: {cmd.name} ignored (send cancel first)")
                return
            self.task = cmd
            self.cancel.clear()
        threading.Thread(target=self.run_task, args=(cmd,), daemon=True).start()
        self.publish()

    # --- tasks ---
    def run_task(self, cmd):
        try:
            st = self.fresh_status()
            if st is None or not st.connected or arm_fault(st):
                raise RuntimeError(self.current()[2])
            if not (st.powered_on and st.enabled):
                # enabling is the operator's decision (JAKA app / jaka_node ~/enable), not the rover's
                raise RuntimeError("arm is not powered on / enabled")
            if cmd.name == "stow":
                self.stow()
            elif cmd.name == "pick":
                raise RuntimeError("pick is not implemented yet")
            result = ("done", "", cmd.id)
        except Cancelled:
            st = self.fresh_status()
            fault = arm_fault(st) if st else ""
            result = ("failed", fault, cmd.id) if fault else ("cancelled", "cancel received", cmd.id)
        except Exception as e:   # noqa: BLE001 - every failure must reach the rover
            result = ("failed", str(e), cmd.id)
        with self.lock:
            self.task, self.result = None, result
        self.get_logger().info(f"task {cmd.name} {cmd.id}: {result[0]} {result[1]}".rstrip())
        self.publish()

    def check_cancel(self):
        if self.cancel.is_set():
            raise Cancelled()

    def wait_future(self, fut, timeout, what):
        deadline = time.monotonic() + timeout
        while not fut.done():
            if time.monotonic() > deadline:
                self.stop_arm()
                raise RuntimeError(f"{what}: timeout")
            if self.cancel.is_set():
                self.stop_arm()
                fut.cancel()
                raise Cancelled()
            time.sleep(0.05)
        return fut.result()

    def move_joints_deg(self, joints_deg, speed_deg):
        self.check_cancel()
        if not self.move_cli.wait_for_service(timeout_sec=2.0):
            raise RuntimeError("jaka_node is not running (/jaka/move_joints)")
        req = MoveJoints.Request(positions=[math.radians(a) for a in joints_deg],
                                 speed=math.radians(speed_deg), wait=True)
        res = self.wait_future(self.move_cli.call_async(req),
                               self.get_parameter("motion_timeout").value, "move_joints")
        self.check_cancel()
        if not res.success:
            raise RuntimeError(f"move_joints: {res.message}")

    def stow(self):
        self.move_joints_deg(self.home, self.get_parameter("stow_speed_deg").value)

    def stop_arm(self):
        if self.stop_cli.service_is_ready():
            self.stop_cli.call_async(Trigger.Request())
        else:
            self.get_logger().error("cannot stop the arm: /jaka/stop not available")


def _check_domain():
    """Domain 0 is the rover's: never join it by accident (the bridge relays /arm/* for us)."""
    if os.environ.get("ROS_DOMAIN_ID", "") in ("", "0") and os.environ.get("AGRO_ALLOW_DOMAIN0") != "1":
        sys.exit("ROS_DOMAIN_ID is not set (= domain 0, the rover's). Run: source ~/diploma/env.sh")


def main():
    _check_domain()
    rclpy.init()
    node = ArmInterface()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
