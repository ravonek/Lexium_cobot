"""Pose conversions between JAKA and ROS.

JAKA cartesian pose: [x, y, z, rx, ry, rz] in mm and degrees, rotation R = Rz(rz) @ Ry(ry) @ Rx(rx)
(fixed-axis XYZ roll-pitch-yaw; verified on the real controller with kine_forward, 2026-11-12).
ROS pose: meters + quaternion (x, y, z, w).
"""
import math


def rpy_to_quat(roll, pitch, yaw):
    """Fixed-axis XYZ RPY (rad) -> quaternion (x, y, z, w)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def quat_to_rpy(x, y, z, w):
    """Quaternion -> fixed-axis XYZ RPY (rad)."""
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def jaka_to_ros(cart):
    """[mm, mm, mm, deg, deg, deg] -> ((x, y, z) m, (qx, qy, qz, qw))."""
    pos = tuple(v / 1000.0 for v in cart[:3])
    return pos, rpy_to_quat(*(math.radians(a) for a in cart[3:6]))


def ros_to_jaka(pos, quat):
    """((x, y, z) m, (qx, qy, qz, qw)) -> [mm, mm, mm, deg, deg, deg]."""
    return [v * 1000.0 for v in pos] + [math.degrees(a) for a in quat_to_rpy(*quat)]
