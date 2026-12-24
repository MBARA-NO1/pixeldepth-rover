"""Rover pose from GNSS (position) and the compass (heading) only, without the phone. No ROS.

Heading: the compass (WitMotion true heading of the rover). While the rover drives straight on
good RTK, the heading of the track between two RTK positions is compared with the compass; the
difference (mount offset + local disturbance) is averaged into compass_bias and subtracted.
When the compass is disturbed or missing, the latest track heading is used, then the last heading
is held with a growing uncertainty.

Position: the latest GNSS antenna position, moved to the rover reference point with
antenna_offset (antenna position relative to the reference point: forward, right, up).

Angles in degrees clockwise from true north; ENU positions in metres.
"""
import math
from collections import deque
from dataclasses import dataclass

from .core import circular_mean, wrap180


@dataclass
class GcParams:
    antenna_offset: tuple = (0.0, 0.0, 0.0)   # antenna relative to the rover point: fwd, right, up
    compass_sigma_deg: float = 5.0
    compass_stale_s: float = 1.0
    learn_bias: bool = True
    track_min_dist_m: float = 1.0       # segment length for a track heading
    track_max_hacc_m: float = 0.10      # RTK only
    track_max_gap_s: float = 5.0        # a segment must be driven within this time
    track_max_turn_deg: float = 10.0    # compass change along the segment: straight driving only
    track_valid_s: float = 3.0          # track heading usable this long as a fallback
    track_sigma_deg: float = 3.0
    bias_gate_deg: float = 45.0         # larger compass - track difference: reversing, ignore
    bias_window: int = 30               # average of the last N segments
    hold_drift_deg_per_s: float = 1.0
    gnss_timeout_s: float = 3.0


@dataclass
class GcState:
    state: str = 'waiting_gnss'
    e: float = math.nan
    n: float = math.nan
    u: float = math.nan
    h_acc: float = math.nan
    gnss_age: float = math.nan
    heading: float = math.nan
    heading_sigma: float = math.nan
    heading_source: str = ''
    compass_heading: float = math.nan
    compass_disturbed: bool = False
    compass_bias: float = math.nan
    bias_samples: int = 0
    track_heading: float = math.nan
    track_age: float = math.nan

    @property
    def valid(self):
        return self.state in ('ok', 'gnss_stale')


class GnssCompassFuser:
    def __init__(self, params=None):
        self.p = params or GcParams()
        self._compass = deque()       # (t, heading) of undisturbed readings, last 30 s
        self._compass_last = None     # (t, heading, disturbed)
        self._gnss = None             # (t, e, n, u, hacc)
        self._anchor = None           # (t, e, n) start of the current track segment
        self._track = None            # (t, heading)
        self._biases = deque(maxlen=self.p.bias_window)
        self._last_heading = None     # (t, heading, sigma)

    # ---- inputs ----
    def add_compass(self, t, heading, disturbed=False):
        self._compass_last = (t, heading % 360.0, bool(disturbed))
        if not disturbed:
            self._compass.append((t, heading % 360.0))
            while self._compass and self._compass[0][0] < t - 30.0:
                self._compass.popleft()

    def add_gnss(self, t, e, n, u, hacc):
        self._gnss = (t, e, n, u, hacc)
        if not (math.isfinite(hacc) and hacc <= self.p.track_max_hacc_m):
            self._anchor = None
            return
        if self._anchor is None or t - self._anchor[0] > self.p.track_max_gap_s:
            self._anchor = (t, e, n)
            return
        t0, e0, n0 = self._anchor
        if math.hypot(e - e0, n - n0) < self.p.track_min_dist_m:
            return
        self._anchor = (t, e, n)
        track = math.degrees(math.atan2(e - e0, n - n0)) % 360.0
        self._track = (t, track)   # fallback heading (assumes driving forward)
        seg = [h for (tc, h) in self._compass if t0 <= tc <= t]
        if len(seg) < 2:
            return
        mean = circular_mean(seg, [1.0] * len(seg))
        turn = max(abs(wrap180(h - mean)) for h in seg)
        if turn > self.p.track_max_turn_deg:
            return   # turning: the antenna track is not the body heading
        diff = wrap180(mean - track)
        if abs(diff) > self.p.bias_gate_deg:
            return   # most likely reversing
        self._biases.append(diff)

    # ---- output ----
    @property
    def compass_bias(self):
        if not self._biases:
            return math.nan, 0, math.nan
        b = list(self._biases)
        mean = circular_mean(b, [1.0] * len(b))
        spread = math.sqrt(sum(wrap180(x - mean) ** 2 for x in b) / len(b))
        return mean, len(b), spread

    def state(self, now):
        s = GcState()
        bias, nb, spread = self.compass_bias
        s.compass_bias, s.bias_samples = bias, nb
        if self._track is not None:
            s.track_heading, s.track_age = self._track[1], now - self._track[0]

        # heading
        c = self._compass_last
        fresh = c is not None and now - c[0] <= self.p.compass_stale_s
        if c is not None:
            s.compass_heading, s.compass_disturbed = c[1], c[2]
        if fresh and not c[2]:
            if self.p.learn_bias and nb > 0:
                s.heading = (c[1] - bias) % 360.0
                s.heading_sigma = max(2.0, spread / math.sqrt(nb) + 1.0)
                s.heading_source = 'compass-bias'
            else:
                s.heading, s.heading_sigma, s.heading_source = (
                    c[1], self.p.compass_sigma_deg, 'compass')
        elif self._track is not None and s.track_age <= self.p.track_valid_s:
            s.heading, s.heading_sigma, s.heading_source = (
                self._track[1], self.p.track_sigma_deg, 'track')
        elif self._last_heading is not None:
            t0, h0, sig0 = self._last_heading
            s.heading, s.heading_source = h0, 'hold'
            s.heading_sigma = sig0 + self.p.hold_drift_deg_per_s * (now - t0)
        if s.heading_source not in ('', 'hold'):
            self._last_heading = (now, s.heading, s.heading_sigma)

        # position
        if self._gnss is None:
            s.state = 'waiting_gnss'
            return s
        t, e, n, u, hacc = self._gnss
        s.h_acc, s.gnss_age = hacc, max(0.0, now - t)
        fwd, right, up = self.p.antenna_offset
        if (fwd or right) and math.isfinite(s.heading):
            h = math.radians(s.heading)
            e -= fwd * math.sin(h) + right * math.cos(h)
            n -= fwd * math.cos(h) - right * math.sin(h)
        s.e, s.n, s.u = e, n, u - up
        if not math.isfinite(s.heading):
            s.state = 'waiting_heading'
        else:
            s.state = 'ok' if s.gnss_age <= self.p.gnss_timeout_s else 'gnss_stale'
        return s
