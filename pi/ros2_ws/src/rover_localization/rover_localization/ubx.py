"""u-blox UBX framing and NAV-PVT decoding (ZED-F9P). No ROS."""
import struct
from collections import deque
from dataclasses import dataclass

SYNC = b'\xb5\x62'
NAV_PVT = (0x01, 0x07)


def checksum(body):
    a = b = 0
    for x in body:
        a = (a + x) & 0xFF
        b = (b + a) & 0xFF
    return bytes((a, b))


def frame(cls, mid, payload=b''):
    body = bytes((cls, mid)) + struct.pack('<H', len(payload)) + payload
    return SYNC + body + checksum(body)


class UbxReader:
    """Feed bytes, get (cls, id, payload) of complete frames with a valid checksum.
    Other bytes (NMEA, RTCM echoes, noise) are skipped."""

    def __init__(self):
        self._buf = bytearray()

    def feed(self, data):
        self._buf += data
        out = []
        while True:
            i = self._buf.find(SYNC)
            if i < 0:
                del self._buf[:-1]   # keep a trailing 0xb5
                break
            del self._buf[:i]
            if len(self._buf) < 6:
                break
            n = struct.unpack_from('<H', self._buf, 4)[0]
            if n > 8192:
                del self._buf[:2]
                continue
            if len(self._buf) < n + 8:
                break
            body = bytes(self._buf[2:6 + n])
            if checksum(body) == bytes(self._buf[6 + n:8 + n]):
                out.append((body[0], body[1], body[4:]))
                del self._buf[:n + 8]
            else:
                del self._buf[:2]
        return out


@dataclass
class NavPvt:
    itow_ms: int
    fix_type: int
    gnss_fix_ok: bool
    carr_soln: int       # 0 none, 1 float, 2 fixed
    num_sv: int
    lat_deg: float
    lon_deg: float
    height_m: float
    h_msl_m: float
    h_acc_m: float
    v_acc_m: float
    ground_speed_mps: float
    heading_motion_deg: float

    @property
    def rtk(self):
        if not self.gnss_fix_ok or self.fix_type not in (2, 3, 4):
            return 'none'
        return ('single', 'float', 'fixed')[min(self.carr_soln, 2)]


def parse_nav_pvt(p):
    if len(p) < 92:
        raise ValueError(f'NAV-PVT payload {len(p)} bytes')
    itow = struct.unpack_from('<I', p, 0)[0]
    fix_type, flags, _flags2, num_sv = p[20], p[21], p[22], p[23]
    lon, lat, h, hmsl, hacc, vacc = struct.unpack_from('<iiiiII', p, 24)
    gspeed, head_mot = struct.unpack_from('<ii', p, 60)
    return NavPvt(
        itow_ms=itow, fix_type=fix_type, gnss_fix_ok=bool(flags & 1),
        carr_soln=(flags >> 6) & 3, num_sv=num_sv,
        lat_deg=lat * 1e-7, lon_deg=lon * 1e-7, height_m=h / 1000.0, h_msl_m=hmsl / 1000.0,
        h_acc_m=hacc / 1000.0, v_acc_m=vacc / 1000.0,
        ground_speed_mps=gspeed / 1000.0, heading_motion_deg=head_mot * 1e-5)


class EpochClock:
    """Receiver epochs (iTOW) -> Pi clock. NAV-PVT arrives with a delay that varies by 0.2 s, but
    iTOW is exact, so the smallest delay of the last epochs gives the offset between the clocks.
    min_latency_s: that smallest delay. Needs no NTP: the result is on the clock of rx_s."""

    WEEK = 604800.0

    def __init__(self, min_latency_s, window=120):
        self.min_latency_s = min_latency_s
        self._d = deque(maxlen=window)

    def stamp(self, itow_ms, rx_s):
        tow = itow_ms / 1000.0
        ref = self._d[-1] if self._d else rx_s % self.WEEK - tow
        d = rx_s % self.WEEK - tow
        d = ref + (d - ref + self.WEEK / 2) % self.WEEK - self.WEEK / 2    # week rollover
        if self._d and abs(d - ref) > 1.5:    # a clock was set
            self._d.clear()
        self._d.append(d)
        return rx_s - (d - min(self._d)) - self.min_latency_s
