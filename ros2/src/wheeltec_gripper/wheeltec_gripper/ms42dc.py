"""Minimal driver for the WHEELTEC MS42DC stepper gripper board (USB serial, 115200).

Protocol (from the vendor manual):
  command  (11 B): 7B id mode dir microstep POS_H POS_L SPD_H SPD_L xor 7D
                   mode 0x02 = position; dir 0 = open (CCW), 1 = close (CW);
                   POS = relative angle in 0.1 deg; SPD = speed in 0.1 rad/s;
                   xor = XOR of the first 9 bytes.
  status request:  7B id 00 00 00 00 00 00 00 xor 7D
  status reply (9 B): id reached SPD_H SPD_L ANG(4 B, signed, 0.1 deg) xor
"""
import os
import select
import termios
import time
import tty
from dataclasses import dataclass

MODE_POSITION = 0x02
DIR_OPEN = 0
DIR_CLOSE = 1
MAX_STEP_DEG = 6553.5  # 16-bit field, 0.1 deg resolution


def _xor(data) -> int:
    c = 0
    for b in data:
        c ^= b
    return c


@dataclass
class Status:
    reached: bool
    speed_rad_s: float
    angle_deg: float


class Ms42dc:
    def __init__(self, port: str, motor_id: int = 1, microstep: int = 32):
        self.port = port
        self.motor_id = motor_id
        self.microstep = microstep
        self.fd = None

    def open(self):
        fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY)
        tty.setraw(fd)
        attrs = termios.tcgetattr(fd)
        attrs[2] |= termios.CLOCAL | termios.CREAD
        attrs[4] = attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIOFLUSH)
        self.fd = fd

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def _frame(self, payload) -> bytes:
        f = bytes([0x7B, self.motor_id, *payload])
        return f + bytes([_xor(f), 0x7D])

    def _read_exact(self, n: int, timeout: float) -> bytes:
        buf = b''
        deadline = time.monotonic() + timeout
        while len(buf) < n:
            left = deadline - time.monotonic()
            if left <= 0:
                break
            r, _, _ = select.select([self.fd], [], [], left)
            if r:
                buf += os.read(self.fd, n - len(buf))
        return buf

    def read_status(self, timeout: float = 0.1) -> Status:
        termios.tcflush(self.fd, termios.TCIFLUSH)
        os.write(self.fd, self._frame([0] * 7))
        r = self._read_exact(9, timeout)
        if len(r) != 9:
            raise IOError(f'status: short reply {r.hex()!r}')
        if _xor(r[:8]) != r[8]:
            raise IOError(f'status: bad checksum {r.hex()}')
        if r[0] != self.motor_id:
            raise IOError(f'status: unexpected id {r[0]}')
        return Status(
            reached=bool(r[1]),
            speed_rad_s=int.from_bytes(r[2:4], 'big') / 10.0,
            angle_deg=int.from_bytes(r[4:8], 'big', signed=True) / 10.0,
        )

    def move_relative(self, delta_deg: float, speed_rad_s: float):
        """Positive delta closes, negative opens."""
        direction = DIR_CLOSE if delta_deg > 0 else DIR_OPEN
        ang = int(round(min(abs(delta_deg), MAX_STEP_DEG) * 10))
        spd = int(round(max(0.1, min(speed_rad_s, 43.9)) * 10))
        os.write(self.fd, self._frame([
            MODE_POSITION, direction, self.microstep,
            ang >> 8, ang & 0xFF, spd >> 8, spd & 0xFF,
        ]))
