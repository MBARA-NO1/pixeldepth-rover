"""Phone <-> Pi protocol v1 (PHONE_PI_INTERFACE.md), without ROS: constants, frame and
angle conversion, and the clock offset estimator. Kept free of rclpy so it is easy to test."""
import math
import statistics
from collections import deque

PROTOCOL_VERSION = 1

# Fields every phone -> Pi message carries (3.2). time_sync_resp is the exception (4.6).
COMMON_FIELDS = ('v', 'type', 'seq', 't_unix_ms', 't_mono_ns', 'map_epoch')
OBSERVATION_TYPES = ('hello', 'pose', 'obstacles', 'markers', 'map_reset')

RTK_VALUES = ('none', 'single', 'float', 'fixed')


def local_to_ros(x_m, forward_m, z_m=0.0):
    """Phone local map (x = right, forward) -> phone_map in REP-103 (x forward, y left, z up)."""
    return float(forward_m), -float(x_m), float(z_m)


def phone_yaw_to_ros_rad(yaw_deg):
    """Phone yaw (degrees, clockwise seen from above) -> ROS yaw (radians, counter-clockwise)."""
    return -math.radians(float(yaw_deg))


def yaw_to_quaternion(yaw_rad):
    """(x, y, z, w) of a rotation about z."""
    half = yaw_rad / 2.0
    return 0.0, 0.0, math.sin(half), math.cos(half)


def num(value, default=math.nan):
    """JSON number or null -> float (null -> default, NaN by default)."""
    return default if value is None else float(value)


def int_or(value, default=-1):
    """JSON integer or null -> int (null -> default)."""
    return default if value is None else int(value)


def json_num(value):
    """float -> JSON value: NaN/inf become null (3.1: missing values are null)."""
    if value is None:
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def missing_common_fields(msg):
    return [k for k in COMMON_FIELDS if k not in msg]


class TimeSyncEstimator:
    """Phone clock -> Pi clock offset from time_sync round trips (section 5).

    Each sample: the Pi sent pi_t1, the phone stamped phone_mono at reception, the Pi got the
    answer at pi_t2. offset = (pi_t1 + pi_t2) / 2 - phone_mono. Of the last `window` samples,
    the `best` ones with the smallest round trip are used; the estimate is their median and the
    spread is max - min.
    """

    def __init__(self, window=30, best=5, min_samples=3, max_rtt_ns=500_000_000):
        self.window = window
        self.best = best
        self.min_samples = min_samples
        self.max_rtt_ns = max_rtt_ns
        self._samples = deque(maxlen=window)  # (rtt_ns, offset_ns)
        self.offset_ns = None
        self.rtt_ns = None
        self.spread_ns = None
        self.samples_used = 0

    def reset(self):
        self._samples.clear()
        self.offset_ns = self.rtt_ns = self.spread_ns = None
        self.samples_used = 0

    @property
    def samples_total(self):
        return len(self._samples)

    @property
    def valid(self):
        return self.offset_ns is not None

    def add(self, pi_t1_ns, pi_t2_ns, phone_mono_ns):
        """Add one round trip. Returns False if the sample was rejected."""
        rtt = pi_t2_ns - pi_t1_ns
        if rtt < 0 or rtt > self.max_rtt_ns:
            return False
        self._samples.append((rtt, (pi_t1_ns + pi_t2_ns) // 2 - phone_mono_ns))
        if len(self._samples) >= self.min_samples:
            used = sorted(self._samples)[:self.best]
            offsets = [o for _, o in used]
            self.offset_ns = int(statistics.median(offsets))
            self.rtt_ns = used[0][0]
            self.spread_ns = max(offsets) - min(offsets)
            self.samples_used = len(used)
        return True

    def to_pi_ns(self, phone_mono_ns):
        return None if self.offset_ns is None else phone_mono_ns + self.offset_ns
