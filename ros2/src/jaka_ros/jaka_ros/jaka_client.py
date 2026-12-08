"""Minimal JAKA cobot TCP client (JSON protocol: port 10001 commands, 10000 status)."""
import json
import socket
import time

ROBOT_IP = "10.5.5.100"
CMD_PORT = 10001
STATUS_PORT = 10000


class JakaClient:
    def __init__(self, ip=ROBOT_IP, timeout=5.0):
        self.ip = ip
        self.sock = socket.create_connection((ip, CMD_PORT), timeout)
        self.sock.settimeout(timeout)
        self._dec = json.JSONDecoder()

    def _recv_json(self, sock):
        buf = ""
        while True:
            chunk = sock.recv(65536)
            if not chunk:
                raise ConnectionError("connection closed")
            buf += chunk.decode(errors="ignore")
            try:
                obj, _ = self._dec.raw_decode(buf.lstrip())
                return obj
            except ValueError:
                continue

    def cmd(self, name, **params):
        msg = {"cmdName": name, **params}
        self.sock.sendall(json.dumps(msg).encode())
        resp = self._recv_json(self.sock)
        if str(resp.get("errorCode", "0")) != "0":
            raise RuntimeError(f"{name} failed: {resp}")
        return resp

    def status(self):
        """One snapshot from the status stream (port 10000)."""
        with socket.create_connection((self.ip, STATUS_PORT), 3) as s:
            return self._recv_json(s)

    # --- convenience ---
    def state(self):
        return self.cmd("get_robot_state")

    def joints(self):
        return self.cmd("get_joint_pos")["joint_pos"]

    def tcp(self):
        return self.cmd("get_tcp_pos")["tcp_pos"]

    def power_on(self):
        return self.cmd("power_on")

    def enable(self):
        return self.cmd("enable_robot")

    def disable(self):
        return self.cmd("disable_robot")

    def stop(self):
        return self.cmd("stop_program")

    def joint_move(self, joints, speed=10.0, accel=20.0, relative=False):
        """joints in degrees, speed in deg/s, accel in deg/s^2."""
        return self.cmd("joint_move", relFlag=1 if relative else 0,
                        jointPosition=list(joints), speed=speed, accel=accel)

    def linear_move(self, cart, speed=20.0, accel=50.0):
        """Straight-line TCP move to an absolute pose [x, y, z (mm), rx, ry, rz (deg)].
        speed in mm/s, accel in mm/s^2."""
        return self.cmd("moveL", relFlag=0, cartPosition=list(cart), speed=speed, accel=accel)

    def kine_forward(self, joints):
        """joints (deg) -> TCP pose [mm, deg]. Does not move the robot."""
        return self.cmd("kine_forward", jointPosition=list(joints))["cartPosition"]

    def kine_inverse(self, cart, ref_joints):
        """TCP pose [mm, deg] -> joints (deg), solution closest to ref_joints.
        Raises RuntimeError if the pose is unreachable. Does not move the robot."""
        return self.cmd("kine_inverse", jointPosition=list(ref_joints),
                        cartPosition=list(cart))["jointPosition"]

    def wait_in_position(self, timeout=30.0):
        t0 = time.time()
        time.sleep(0.3)
        while time.time() - t0 < timeout:
            st = self.status()
            if st.get("in_position") and not st.get("paused"):
                return st
            if st.get("protective_stop") or st.get("emergency_stop") or st.get("collision_stop"):
                raise RuntimeError(f"robot stopped: {st.get('error_msg')}")
            time.sleep(0.1)
        raise TimeoutError("motion did not finish")

    def close(self):
        self.sock.close()


if __name__ == "__main__":
    import sys
    r = JakaClient()
    try:
        print("state :", r.state())
        print("joints:", r.joints())
        print("tcp   :", r.tcp())
        if "--wiggle" in sys.argv:
            start = r.joints()
            print("J6 +5 deg ...")
            r.joint_move([0, 0, 0, 0, 0, 5], speed=5, accel=10, relative=True)
            r.wait_in_position()
            print("joints:", r.joints())
            print("back ...")
            r.joint_move(start, speed=5, accel=10)
            r.wait_in_position()
            print("joints:", r.joints())
    except KeyboardInterrupt:
        r.stop()
        raise
    finally:
        r.close()
