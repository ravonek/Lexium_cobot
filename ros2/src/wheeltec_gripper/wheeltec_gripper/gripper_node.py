"""ROS2 node for the WHEELTEC MS42DC soft gripper.

Interfaces (all under the node namespace, default /wheeltec_gripper):
  ~/command      std_msgs/Float64       target closure 0.0 (open) .. 1.0 (closed), non-blocking
  ~/open         std_srvs/Trigger       open fully, returns when motion finished
  ~/close        std_srvs/Trigger       close until fully closed or an object stops the fingers
  ~/grip         std_srvs/Trigger       gentle grasp: close at grip_speed only up to grip_angle_deg.
                                        The motor is position-controlled (no current limit), so the
                                        squeeze force is set by how far past first contact the soft
                                        fingers are driven: lower grip_angle_deg = softer grip.
                                        Tune at runtime: ros2 param set /wheeltec_gripper grip_angle_deg X
  ~/joint_states sensor_msgs/JointState motor angle [rad] and speed [rad/s]
  ~/closure      std_msgs/Float64       current closure 0..1
  ~/grasped      std_msgs/Bool          true when last close stopped early on an object
"""
import math
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64
from std_srvs.srv import Trigger

from .ms42dc import Ms42dc



def _check_domain():
    """Domain 0 is the rover's (chassis, /odom, /cmd_vel): never join it by accident."""
    import os
    import sys
    if os.environ.get("ROS_DOMAIN_ID", "") in ("", "0") and os.environ.get("AGRO_ALLOW_DOMAIN0") != "1":
        sys.exit("ROS_DOMAIN_ID is not set (= domain 0, the rover's). Run: source ~/diploma/env.sh")

class GripperNode(Node):
    def __init__(self):
        super().__init__('wheeltec_gripper')
        p = self.declare_parameter
        self.port = p('port', '/dev/ttyACM0').value
        self.motor_id = p('motor_id', 1).value
        self.microstep = p('microstep', 32).value
        self.open_deg = p('open_angle_deg', 21.0).value
        self.closed_deg = p('closed_angle_deg', 1871.0).value
        self.speed = p('speed', 10.0).value
        p('grip_angle_deg', 1871.0)   # read on every ~/grip call, so `ros2 param set` takes effect
        p('grip_speed', 5.0)
        self.poll_rate = p('poll_rate', 20.0).value
        self.stall_tol = p('stall_tolerance_deg', 30.0).value
        self.move_timeout = p('move_timeout', 15.0).value
        self.joint_name = p('joint_name', 'gripper_joint').value

        self.dev = Ms42dc(self.port, self.motor_id, self.microstep)
        self.dev.open()
        self.lock = threading.Lock()

        self.status = None
        self.target = None
        self.cmd_time = 0.0
        self.moving = False
        self.grasped = False
        self.done = threading.Event()
        self.done.set()

        cb = ReentrantCallbackGroup()
        self.pub_js = self.create_publisher(JointState, '~/joint_states', 10)
        self.pub_closure = self.create_publisher(Float64, '~/closure', 10)
        self.pub_grasped = self.create_publisher(Bool, '~/grasped', 10)
        self.create_subscription(Float64, '~/command', self.on_command, 10, callback_group=cb)
        self.create_service(Trigger, '~/open', self.on_open, callback_group=cb)
        self.create_service(Trigger, '~/close', self.on_close, callback_group=cb)
        self.create_service(Trigger, '~/grip', self.on_grip, callback_group=cb)
        self.create_timer(1.0 / self.poll_rate, self.poll, callback_group=cb)

        self.poll()
        if self.status is None:
            self.get_logger().error(f'no reply from gripper on {self.port} (power on? DIP2?)')
        else:
            self.get_logger().info(
                f'gripper on {self.port}, angle {self.status.angle_deg:.1f} deg')

    # --- helpers -----------------------------------------------------------
    def closure_of(self, angle):
        span = self.closed_deg - self.open_deg
        return min(1.0, max(0.0, (angle - self.open_deg) / span))

    def move_to(self, angle_deg, speed=None):
        angle_deg = min(max(angle_deg, self.open_deg), self.closed_deg)
        with self.lock:
            if self.status is None:
                raise IOError('gripper status unknown')
            delta = angle_deg - self.status.angle_deg
            self.target = angle_deg
            self.grasped = False
            if abs(delta) < 0.5:
                self.moving = False
                self.done.set()
                return
            self.dev.move_relative(delta, speed or self.get_parameter('speed').value)
            self.cmd_time = time.monotonic()
            self.moving = True
            self.done.clear()

    def wait_done(self):
        ok = self.done.wait(self.move_timeout)
        s = self.status
        if not ok:
            return False, f'timeout, angle {s.angle_deg:.1f} deg'
        if self.grasped:
            return True, f'grasped object at {s.angle_deg:.1f} deg (closure {self.closure_of(s.angle_deg):.2f})'
        return True, f'reached {s.angle_deg:.1f} deg (closure {self.closure_of(s.angle_deg):.2f})'

    # --- callbacks ---------------------------------------------------------
    def poll(self):
        with self.lock:
            try:
                s = self.dev.read_status()
            except (IOError, OSError) as e:
                self.get_logger().warn(f'status read failed: {e}', throttle_duration_sec=2.0)
                return
            self.status = s
            # ignore the 'reached' flag right after a command: motion may not have started yet
            if self.moving and s.reached and time.monotonic() - self.cmd_time > 0.2:
                self.moving = False
                closing_short = self.target - s.angle_deg > self.stall_tol
                self.grasped = closing_short and self.target > self.open_deg
                self.done.set()

        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = [self.joint_name]
        js.position = [math.radians(s.angle_deg)]
        js.velocity = [s.speed_rad_s]
        self.pub_js.publish(js)
        self.pub_closure.publish(Float64(data=self.closure_of(s.angle_deg)))
        self.pub_grasped.publish(Bool(data=self.grasped))

    def on_command(self, msg):
        c = min(1.0, max(0.0, msg.data))
        try:
            self.move_to(self.open_deg + c * (self.closed_deg - self.open_deg))
        except (IOError, OSError) as e:
            self.get_logger().error(f'command failed: {e}')

    def _service(self, angle, resp, speed=None):
        try:
            self.move_to(angle, speed)
            resp.success, resp.message = self.wait_done()
        except (IOError, OSError) as e:
            resp.success, resp.message = False, str(e)
        return resp

    def on_open(self, req, resp):
        return self._service(self.open_deg, resp)

    def on_close(self, req, resp):
        return self._service(self.closed_deg, resp)

    def on_grip(self, req, resp):
        cap = min(self.get_parameter('grip_angle_deg').value, self.closed_deg)
        resp = self._service(cap, resp, self.get_parameter('grip_speed').value)
        if resp.success and not self.grasped:
            # reached the cap without stalling: the fingers hold the object with the set squeeze
            resp.message = f'holding at grip limit {cap:.0f} deg; ' + resp.message
        return resp

    def destroy_node(self):
        self.dev.close()
        super().destroy_node()


def main():
    _check_domain()
    rclpy.init()
    node = GripperNode()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
