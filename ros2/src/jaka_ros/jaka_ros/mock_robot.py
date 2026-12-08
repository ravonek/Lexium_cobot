"""Fake JAKA controller speaking the same TCP/JSON protocol as the real robot.

Port 10001: request/response commands ({"cmdName": ...} -> {"cmdName", "errorCode", "errorMsg", ...})
Port 10000: status stream (JSON snapshots, ~20 Hz, same key names as the real controller)

Kinematics: a generic 6-axis UR-like DH model (NOT the exact JAKA geometry), with numeric IK,
so that get_tcp_pos / kine_forward / kine_inverse / moveL are mutually consistent.
Pose format and rotation convention match the real robot: [mm, mm, mm, deg, deg, deg],
R = Rz(rz) @ Ry(ry) @ Rx(rx).
moveL: the target is solved with IK and reached by joint interpolation (the path is not a
perfect straight line; good enough to test the software stack).

Usage: mock_robot [--host 127.0.0.1]
"""
import argparse
import json
import math
import socketserver
import threading
import time

import numpy as np

CMD_PORT = 10001
STATUS_PORT = 10000

# standard DH: a (mm), alpha (rad), d (mm), joint offset (deg)
DH = [(0.0, math.pi / 2, 120.0, 0.0),
      (-360.0, 0.0, 0.0, 0.0),
      (-300.0, 0.0, 0.0, 0.0),
      (0.0, math.pi / 2, 115.0, 0.0),
      (0.0, -math.pi / 2, 115.0, 0.0),
      (0.0, 0.0, 105.0, 0.0)]
HOME = [0.0, 90.0, 90.0, 90.0, -90.0, 0.0]


def fk_matrix(joints_deg):
    T = np.eye(4)
    for (a, alpha, d, off), q in zip(DH, joints_deg):
        th = math.radians(q + off)
        ct, st, ca, sa = math.cos(th), math.sin(th), math.cos(alpha), math.sin(alpha)
        T = T @ np.array([[ct, -st * ca, st * sa, a * ct],
                          [st, ct * ca, -ct * sa, a * st],
                          [0, sa, ca, d],
                          [0, 0, 0, 1]])
    return T


def rot_to_rpy(R):
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    if abs(math.cos(pitch)) > 1e-9:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:  # gimbal lock
        roll, yaw = math.atan2(-R[1, 2], R[1, 1]), 0.0
    return [math.degrees(a) for a in (roll, pitch, yaw)]


def rpy_to_rot(rx, ry, rz):
    a, b, c = (math.radians(v) for v in (rx, ry, rz))
    Rx = np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])
    Ry = np.array([[math.cos(b), 0, math.sin(b)], [0, 1, 0], [-math.sin(b), 0, math.cos(b)]])
    Rz = np.array([[math.cos(c), -math.sin(c), 0], [math.sin(c), math.cos(c), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def fk(joints_deg):
    T = fk_matrix(joints_deg)
    return list(T[:3, 3]) + rot_to_rpy(T[:3, :3])


def ik(cart, ref_deg, iters=200):
    """Damped least squares from ref_deg. Returns joints (deg) or None if not converged."""
    p_goal = np.array(cart[:3])
    R_goal = rpy_to_rot(*cart[3:6])
    q = np.radians(ref_deg).astype(float)
    for _ in range(iters):
        T = fk_matrix(np.degrees(q))
        dp = p_goal - T[:3, 3]
        dR = R_goal @ T[:3, :3].T
        w = 0.5 * np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]])
        err = np.concatenate([dp / 1000.0, w])  # m and rad
        if np.linalg.norm(dp) < 0.01 and np.linalg.norm(w) < 1e-5:
            return [float(v) for v in np.degrees(q)]
        J = np.zeros((6, 6))  # numeric Jacobian
        for i in range(6):
            dq = np.zeros(6)
            dq[i] = 1e-6
            T2 = fk_matrix(np.degrees(q + dq))
            J[:3, i] = (T2[:3, 3] - T[:3, 3]) / 1000.0 / 1e-6
            dR2 = T2[:3, :3] @ T[:3, :3].T
            J[3:, i] = 0.5 * np.array([dR2[2, 1] - dR2[1, 2], dR2[0, 2] - dR2[2, 0],
                                       dR2[1, 0] - dR2[0, 1]]) / 1e-6
        lam = 0.01
        q += J.T @ np.linalg.solve(J @ J.T + lam * np.eye(6), err)
    return None


class Sim:
    def __init__(self):
        self.lock = threading.Lock()
        self.powered = False
        self.enabled = False
        self.joints = list(HOME)  # deg
        self.target = list(self.joints)
        self.speeds = [10.0] * 6  # deg/s per joint, synchronized so all joints arrive together
        self.jog = None           # (coord_map, axis, velocity) of a continuous jog
        self.jog_violations = 0   # 2nd continuous jog while jogging: the REAL controller hangs on that
        threading.Thread(target=self._loop, daemon=True).start()
        threading.Thread(target=self._jog_loop, daemon=True).start()

    def _jog_loop(self):
        """Continuous jog: joints at deg/s (coord 1) or the TCP along/about base axes (coord 0)."""
        dt = 0.05
        while True:
            time.sleep(dt)
            with self.lock:
                if not self.jog or not self.enabled:
                    continue
                coord, axis, vel = self.jog
                if coord == 1:
                    self.joints[axis] += vel * dt
                else:
                    cart = self.tcp()
                    cart[axis] += vel * dt
                    sol = ik(cart, self.joints, iters=50)
                    if sol is None:
                        self.jog = None          # like a controller stopping at the workspace limit
                        continue
                    self.joints = sol
                self.target = list(self.joints)

    def _loop(self):
        dt = 0.01
        while True:
            with self.lock:
                for i in range(6):
                    step = self.speeds[i] * dt
                    d = self.target[i] - self.joints[i]
                    self.joints[i] += max(-step, min(step, d))
            time.sleep(dt)

    def _go(self, target, speed):
        """Synchronized joint motion: the largest joint moves at `speed` deg/s."""
        diffs = [abs(t - j) for t, j in zip(target, self.joints)]
        dur = max(max(diffs) / max(speed, 0.1), 1e-3)
        self.speeds = [max(d / dur, 1e-3) for d in diffs]
        self.target = [float(a) for a in target]

    def in_position(self):
        return all(abs(t - j) < 1e-3 for t, j in zip(self.target, self.joints))

    def tcp(self):
        return fk(self.joints)

    def handle(self, req):
        name = req.get("cmdName", "")
        ok = {"cmdName": name, "errorCode": "0", "errorMsg": ""}
        with self.lock:
            if name == "power_on":
                self.powered = True
            elif name == "power_off":
                self.powered = self.enabled = False
            elif name == "enable_robot":
                if not self.powered:
                    return {**ok, "errorCode": "2", "errorMsg": "robot is not powered on"}
                self.enabled = True
            elif name == "disable_robot":
                self.enabled = False
                self.jog = None
                self.target = list(self.joints)
            elif name == "jog":
                mode, coord, axis = req.get("jog_mode"), req.get("coord_map", 1), req.get("jnum", 0)
                if mode == 0:
                    self.jog = None
                    self.target = list(self.joints)
                elif not self.enabled:
                    return {**ok, "errorCode": "2", "errorMsg": "robot is not enabled"}
                elif mode == 1:
                    if self.jog is not None:
                        self.jog_violations += 1
                        print("[mock] WARNING: continuous jog sent while jogging - the real controller HANGS here",
                              flush=True)
                        return {**ok, "errorCode": "2", "errorMsg": "jog while jogging (real controller hangs)"}
                    self.jog = (coord, axis, float(req.get("jogvel", 0.0)))
                elif mode == 2 and coord == 1:
                    t = list(self.joints)
                    t[axis] += float(req.get("poscmd", 0.0))
                    self._go(t, abs(float(req.get("jogvel", 10.0))))
            elif name == "stop_program":
                self.target = list(self.joints)
            elif name == "get_robot_state":
                ok.update(power="powered_on" if self.powered else "powered_off",
                          enable="robot_enabled" if self.enabled else "robot_disabled")
            elif name == "get_joint_pos":
                ok["joint_pos"] = [round(a, 6) for a in self.joints]
            elif name == "get_tcp_pos":
                ok["tcp_pos"] = [round(v, 6) for v in self.tcp()]
            elif name == "kine_forward":
                pos = req.get("jointPosition")
                if not isinstance(pos, list) or len(pos) != 6:
                    return {**ok, "errorCode": "2", "errorMsg": "Exception:function call failed"}
                ok["cartPosition"] = fk(pos)
            elif name == "kine_inverse":
                ref, cart = req.get("jointPosition"), req.get("cartPosition")
                sol = ik(cart, ref) if isinstance(cart, list) and len(cart) == 6 and \
                    isinstance(ref, list) and len(ref) == 6 else None
                if sol is None:
                    return {**ok, "errorCode": "2", "errorMsg": "call kine_inverse failed"}
                ok["jointPosition"] = sol
            elif name in ("joint_move", "moveL"):
                if not self.enabled:
                    return {**ok, "errorCode": "2", "errorMsg": "robot is not enabled"}
                rel = req.get("relFlag", 0) == 1
                if name == "joint_move":
                    pos = req.get("jointPosition")
                    if not isinstance(pos, list) or len(pos) != 6:
                        return {**ok, "errorCode": "1", "errorMsg": "bad jointPosition"}
                    if rel:
                        pos = [a + b for a, b in zip(self.joints, pos)]
                    self._go(pos, float(req.get("speed", 10.0)))
                else:
                    cart = req.get("cartPosition")
                    if not isinstance(cart, list) or len(cart) != 6:
                        return {**ok, "errorCode": "1", "errorMsg": "bad cartPosition"}
                    if rel:
                        cart = [a + b for a, b in zip(self.tcp(), cart)]
                    sol = ik(cart, self.joints)
                    if sol is None:
                        return {**ok, "errorCode": "2", "errorMsg": "moveL: target unreachable"}
                    # convert mm/s to an approximate joint speed: ~1 deg per 6 mm at this arm size
                    dist = math.dist(self.tcp()[:3], cart[:3])
                    dur = max(dist / max(float(req.get("speed", 20.0)), 0.1), 0.05)
                    jmax = max(abs(s - j) for s, j in zip(sol, self.joints))
                    self._go(sol, max(jmax / dur, 0.1))
            else:
                return {**ok, "errorCode": "1", "errorMsg": f"unknown command {name}"}
        return ok


SIM = None


class CmdHandler(socketserver.BaseRequestHandler):
    def handle(self):
        dec = json.JSONDecoder()
        buf = ""
        while True:
            try:
                chunk = self.request.recv(65536)
            except OSError:
                return
            if not chunk:
                return
            buf += chunk.decode(errors="ignore")
            while True:
                buf = buf.lstrip()
                try:
                    req, end = dec.raw_decode(buf)
                except ValueError:
                    break
                buf = buf[end:]
                resp = SIM.handle(req)
                if not str(req.get("cmdName", "")).startswith("get_"):
                    print(f"[cmd] {req.get('cmdName')} -> errorCode {resp['errorCode']}", flush=True)
                self.request.sendall(json.dumps(resp).encode())


class StatusHandler(socketserver.BaseRequestHandler):
    def handle(self):
        while True:
            with SIM.lock:
                st = {
                    "joint_position": list(SIM.joints),
                    "cartesian_position": SIM.tcp(),
                    "in_position": SIM.in_position() and SIM.jog is None,
                    "paused": False,
                    "powered_on": SIM.powered,
                    "enabled": SIM.enabled,
                    "protective_stop": False,
                    "emergency_stop": False,
                    "collision_stop": False,
                    "error_msg": "",
                }
            try:
                self.request.sendall(json.dumps(st).encode())
            except OSError:
                return
            time.sleep(0.05)


class Server(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    global SIM
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    args, _ = ap.parse_known_args()  # ignore ROS args when started from a launch file
    SIM = Sim()
    servers = [Server((args.host, CMD_PORT), CmdHandler), Server((args.host, STATUS_PORT), StatusHandler)]
    for s in servers:
        threading.Thread(target=s.serve_forever, daemon=True).start()
    print(f"mock JAKA listening on {args.host}:{CMD_PORT} (cmd) and :{STATUS_PORT} (status)", flush=True)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        for s in servers:
            s.shutdown()


if __name__ == "__main__":
    main()
