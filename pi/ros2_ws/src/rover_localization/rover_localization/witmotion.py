"""WitMotion IMU serial packets (0x55 0x5x, 11 bytes) and the calibrated, tilt-compensated
magnetic heading. No ROS.

Sensor frame: X forward, Y left, Z up (right-handed). The roll/pitch convention
(level = Ry(pitch) @ Rx(roll) @ m) was checked on the calibration recording of 2026-12-10:
it is the one that keeps the vertical field component constant while tilting.
"""
import json
import math
import struct

ANGLE = 0x53
MAG = 0x54


class WitReader:
    """Feed bytes, get (kind, (a, b, c)) with the three int16 values of valid packets."""

    def __init__(self):
        self._buf = bytearray()

    def feed(self, data):
        self._buf += data
        out = []
        while len(self._buf) >= 11:
            if self._buf[0] != 0x55 or not 0x50 <= self._buf[1] <= 0x5F \
                    or sum(self._buf[:10]) & 0xFF != self._buf[10]:
                del self._buf[0]
                continue
            out.append((self._buf[1], struct.unpack_from('<hhh', self._buf, 2)))
            del self._buf[:11]
        return out


def angles_deg(raw):
    return tuple(v / 32768.0 * 180.0 for v in raw)


class MagCalibration:
    """m_cal = matrix @ (m_raw - offset), as written by compass_calib/fit_mag.py."""

    def __init__(self, offset, matrix, radius=float('nan')):
        self.offset = [float(v) for v in offset]
        self.matrix = [[float(v) for v in row] for row in matrix]
        self.radius = float(radius)

    @classmethod
    def load(cls, path):
        with open(path) as f:
            d = json.load(f)
        return cls(d['offset'], d['matrix'], d.get('radius_mean', float('nan')))

    def apply(self, raw):
        d = [raw[i] - self.offset[i] for i in range(3)]
        return [sum(self.matrix[i][j] * d[j] for j in range(3)) for i in range(3)]


def level(m, roll_deg, pitch_deg):
    """Rotate a sensor-frame vector into the horizontal frame: Ry(pitch) @ Rx(roll) @ m."""
    r, p = math.radians(roll_deg), math.radians(pitch_deg)
    x, y, z = m
    y, z = y * math.cos(r) - z * math.sin(r), y * math.sin(r) + z * math.cos(r)
    x, z = x * math.cos(p) + z * math.sin(p), -x * math.sin(p) + z * math.cos(p)
    return x, y, z


def heading(m_cal, roll_deg, pitch_deg):
    """(magnetic heading of the X axis in degrees clockwise from north, |m|, dip in degrees)."""
    x, y, z = level(m_cal, roll_deg, pitch_deg)
    hdg = math.degrees(math.atan2(y, x)) % 360.0
    return hdg, math.sqrt(x * x + y * y + z * z), math.degrees(math.atan2(-z, math.hypot(x, y)))
