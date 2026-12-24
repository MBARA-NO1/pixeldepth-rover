"""Dummy phone (PHONE_PI_INTERFACE.md 9, item 2): a ROS 2 node that publishes what the Pixel 6a
app publishes (spec v0.8: the phone is a ROS 2 node).

Publishes hello and map_epoch (latched), pose / compass_heading / ground (10 Hz), obstacles (2 Hz)
and markers (2 Hz) on /phone/..., answers /phone/time_sync_req at once and stamps its messages
with the latest /phone/time_offset, like PiLink.kt. The vehicle drives a slow right-hand curve
from the local map origin; obstacles and one ArUco marker (id 17) sit at fixed local positions.
Scenario options inject the events the Pi has to handle (map reset, tracking loss, silence, no
compass).

    ros2 run phone_bridge dummy_phone --duration 20
"""
import argparse
import collections
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Header

from geometry_msgs.msg import PoseStamped
from phone_interfaces.msg import (CompassHeading, GroundEstimate, MapEpoch, MarkerArray,
                                  ObstacleArray, PhoneHello, PiStatus, TimeOffset,
                                  TimeSyncRequest, TimeSyncResponse)

from . import convert

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
OFFSET_MAX_AGE_S = 30.0   # like PiLink.kt: an older /phone/time_offset is not used

LAG_NS = 165_000_000   # observation time = ARCore capture, about 165 ms before update() (3.2)

# Fixed scene in the local map of epoch 0 (x right, forward), see 4.3 / 4.4
OBSTACLES = [  # x, forward, width, length, height, cells
    (0.30, 4.80, 0.20, 0.30, 0.08, 5),
    (-1.00, 2.50, 0.40, 0.30, 0.15, 12),
    (1.60, 6.20, 0.30, 0.30, 0.10, 9),
]
MARKERS = [(17, -0.50, 3.10, 0.02)]   # id, x, forward, height (in view from the start)
RANGE_M = 3.5
HALF_FOV_DEG = 40.0


def mono_ns():
    """Stand-in for SystemClock.elapsedRealtimeNanos() (time since boot, incl. suspend)."""
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


class DummyPhone(Node):

    def __init__(self, duration=None, rate_hz=10.0, obstacles_hz=2.0, markers_hz=2.0,
                 speed_mps=0.3, yaw_rate_dps=3.0, heading_offset_deg=90.0, clock_offset_s=0.0,
                 map_reset_at=None, tracking_loss=None, silence=None, no_compass=False,
                 verbose=True):
        super().__init__('dummy_phone')
        self.duration = duration
        self.rate_hz = rate_hz
        self.obstacles_every = max(1, round(rate_hz / obstacles_hz))
        self.markers_every = max(1, round(rate_hz / markers_hz))
        self.speed = speed_mps
        self.yaw_rate = yaw_rate_dps
        self.heading_offset = heading_offset_deg
        self.clock_offset_ns = int(clock_offset_s * 1e9)
        self.map_reset_at = map_reset_at
        self.tracking_loss = tracking_loss   # (start_s, length_s)
        self.silence = silence               # (start_s, length_s): send nothing at all
        self.no_compass = no_compass
        self.verbose = verbose

        self.epoch = 0
        self.x = self.fwd = self.yaw = 0.0
        self.marker_obs = {}   # id -> observations, once registered
        self.sent = collections.Counter()
        self.received = collections.Counter()
        self.last_pi_status = None
        self.offset = None        # (TimeOffset, time.monotonic())
        self.done = False
        self._t0 = time.monotonic()
        self._map_reset_done = False
        self._seq = 0
        self._tick = 0
        self._last_step = time.monotonic()
        self._was_silent = False

        pub = self.create_publisher
        self._pub = {
            'hello': pub(PhoneHello, 'phone/hello', LATCHED),
            'map_epoch': pub(MapEpoch, 'phone/map_epoch', LATCHED),
            'pose': pub(PoseStamped, 'phone/pose', 10),
            'compass_heading': pub(CompassHeading, 'phone/compass_heading', 10),
            'ground': pub(GroundEstimate, 'phone/ground', 10),
            'obstacles': pub(ObstacleArray, 'phone/obstacles', 10),
            'markers': pub(MarkerArray, 'phone/markers', 10),
            'time_sync_resp': pub(TimeSyncResponse, 'phone/time_sync_resp', 10),
        }
        self.create_subscription(TimeSyncRequest, 'phone/time_sync_req', self._on_req, 10)
        self.create_subscription(TimeOffset, 'phone/time_offset', self._on_offset, 10)
        self.create_subscription(PiStatus, 'pi/status', self._on_pi_status, 10)

        hello = self.hello(0)
        header, stamp = self._stamps(hello)
        self._emit('hello', convert.hello_msg(hello, header, stamp))
        self._emit('map_epoch', MapEpoch(header=header, map_epoch=self.epoch, reason='hello'))
        self.create_timer(1.0 / rate_hz, self._on_timer)

    # ---- clocks and scenario ----

    def now_mono(self):
        return mono_ns() + self.clock_offset_ns

    def elapsed(self):
        return time.monotonic() - self._t0

    def _in(self, window):
        return window is not None and window[0] <= self.elapsed() < window[0] + window[1]

    def tracking(self):
        return not self._in(self.tracking_loss)

    def log(self, text):
        if self.verbose:
            print(f'[{self.elapsed():6.1f}s] {text}', flush=True)

    # ---- messages ----

    def _common(self, kind, seq, lag_ns=LAG_NS):
        t_mono = self.now_mono() - lag_ns
        return {'v': 1, 'type': kind, 'seq': seq,
                't_unix_ms': (time.time_ns() - lag_ns) // 1_000_000,
                't_mono_ns': t_mono, 'map_epoch': self.epoch}

    def hello(self, seq):
        m = self._common('hello', seq, lag_ns=0)
        m.update({'device': 'dummy_phone', 'app_version': 'dummy-1',
                  'config': {'mount_height_m': 0.80, 'map_cell_m': 0.10,
                             'aruco_dictionary': 'DICT_7X7_1000', 'aruco_side_m': 0.20,
                             'max_mapping_range_m': RANGE_M}})
        return m

    def pose(self, seq):
        m = self._common('pose', seq)
        tracking = self.tracking()
        m['arcore_ts_ns'] = m['t_mono_ns'] - 12_345   # raw ARCore value; not used by the Pi
        m['t_source'] = 'arcore'
        m['tracking'] = tracking
        m['local'] = ({'x_m': round(self.x, 4), 'forward_m': round(self.fwd, 4),
                       'height_m': 0.80, 'yaw_deg': round(self.yaw, 3)} if tracking else None)
        true = (self.heading_offset + self.yaw) % 360.0
        m['compass'] = None if self.no_compass else {
            'true_heading_deg': round(true, 2), 'magnetic_heading_deg': round((true + 7.5) % 360, 2),
            'declination_deg': -7.5, 'accuracy_deg': 10.0, 'status': 3, 'pitch_deg': -15.0}
        m['ground'] = ({'fit_valid': True, 'camera_height_m': 0.81, 'slope_deg': 1.2,
                        'fit_age_ms': 120, 'source': 'RANSAC'} if tracking else None)
        return m

    def _camera(self):
        return {'x_m': round(self.x, 4), 'forward_m': round(self.fwd, 4),
                'yaw_deg': round(self.yaw, 3)}

    def _visible(self, x, fwd):
        dx, df = x - self.x, fwd - self.fwd
        dist = math.hypot(dx, df)
        bearing = wrap_deg(math.degrees(math.atan2(dx, df)) - self.yaw)
        return dist, bearing, (dist <= RANGE_M and abs(bearing) <= HALF_FOV_DEG)

    def obstacles(self, seq):
        m = self._common('obstacles', seq)
        m['camera'] = self._camera()
        items = []
        for x, fwd, w, ln, h, cells in OBSTACLES:
            dist, bearing, ok = self._visible(x, fwd)
            if ok:
                items.append({'x_m': x, 'forward_m': fwd, 'width_m': w, 'length_m': ln,
                              'height_m': h, 'cells': cells, 'distance_m': round(dist, 3),
                              'bearing_deg': round(bearing, 2)})
        items.sort(key=lambda it: it['distance_m'])
        m['items'] = items
        return m

    def markers(self, seq):
        """None while no marker is registered (4.4: sent only when there is one)."""
        for mid, x, fwd, _ in MARKERS:
            if self._visible(x, fwd)[2]:
                self.marker_obs[mid] = self.marker_obs.get(mid, 0) + 1
        if not self.marker_obs:
            return None
        m = self._common('markers', seq)
        m['camera'] = self._camera()
        m['items'] = [{'id': mid, 'x_m': x, 'forward_m': fwd, 'height_m': h,
                       'observations': self.marker_obs[mid], 'spread_m': 0.03,
                       'last_seen_ago_ms': 400}
                      for mid, x, fwd, h in MARKERS if mid in self.marker_obs]
        return m

    # ---- motion ----

    def step(self, dt):
        if not self.tracking():
            return
        self.yaw = wrap_deg(self.yaw + self.yaw_rate * dt)
        self.x += self.speed * dt * math.sin(math.radians(self.yaw))
        self.fwd += self.speed * dt * math.cos(math.radians(self.yaw))

    def reset_map(self):
        self.epoch += 1
        self.x = self.fwd = self.yaw = 0.0
        self.marker_obs.clear()

        # ---- ROS ----

    def _offset_ns(self):
        """Latest valid clock offset from phone_bridge, or None (too old or not valid yet)."""
        if self.offset is None:
            return None
        msg, at = self.offset
        if not msg.valid or time.monotonic() - at > OFFSET_MAX_AGE_S:
            return None
        return msg.offset_ns

    def _stamps(self, m):
        """(Header, PhoneStamp) like PiLink.kt: observation time on the Pi clock when synced,
        else the phone wall clock."""
        offset = self._offset_ns()
        ns = m['t_unix_ms'] * 1_000_000 if offset is None else m['t_mono_ns'] + offset
        header = Header(stamp=convert.ns_to_time(ns), frame_id='phone_map')
        return header, convert.phone_stamp(m, offset is not None)

    def _emit(self, kind, msg):
        self._pub[kind].publish(msg)
        self.sent[kind] += 1

    def _on_req(self, msg):
        rx_mono, rx_unix_ms = self.now_mono(), time.time_ns() // 1_000_000
        self.received['time_sync_req'] += 1
        if self._in(self.silence):
            return
        self._emit('time_sync_resp', TimeSyncResponse(
            id=msg.id, pi_t1_ns=msg.pi_t1_ns, phone_mono_ns=rx_mono, phone_unix_ms=rx_unix_ms))

    def _on_offset(self, msg):
        self.received['time_offset'] += 1
        self.offset = (msg, time.monotonic())

    def _on_pi_status(self, msg):
        self.received['pi_status'] += 1
        if self.last_pi_status is None:
            self.log(f'pi_status {msg}')
        self.last_pi_status = msg

    def _on_timer(self):
        if self.done:
            return
        if self._done():
            self.done = True
            return
        now = time.monotonic()
        self.step(now - self._last_step)
        self._last_step = now
        self._tick += 1
        if self._in(self.silence):
            if not self._was_silent:
                self.log('silent (sending nothing)')
            self._was_silent = True
            return
        if self._was_silent:
            self.log('talking again')
            self._was_silent = False
        if (self.map_reset_at is not None and not self._map_reset_done
                and self.elapsed() >= self.map_reset_at):
            self._map_reset_done = True
            self.reset_map()
            self._seq += 1
            header, _ = self._stamps(self._common('map_reset', self._seq, lag_ns=0))
            self._emit('map_epoch', MapEpoch(header=header, map_epoch=self.epoch,
                                             reason='map_reset_by_user'))
            self.log(f'map_reset -> epoch {self.epoch}')
        self._seq += 1
        p = self.pose(self._seq)
        header, stamp = self._stamps(p)
        compass = convert.compass_msg(p, header, stamp)
        pose = convert.pose_msg(p, header)
        if pose is not None:
            self._emit('pose', pose)
            ground = convert.ground_msg(p, header, stamp)
            if ground is not None:
                self._emit('ground', ground)
        if compass is not None:
            self._emit('compass_heading', compass)
        if self._tick % self.obstacles_every == 0 and self.tracking():
            self._seq += 1
            o = self.obstacles(self._seq)
            self._emit('obstacles', convert.obstacles_msg(o, *self._stamps(o)))
        if self._tick % self.markers_every == 0 and self.tracking():
            m = self.markers(self._seq + 1)
            if m is not None:
                self._seq += 1
                self._emit('markers', convert.markers_msg(m, *self._stamps(m)))

    def _done(self):
        return self.duration is not None and self.elapsed() >= self.duration

    def expected_offset_ns(self):
        """What the Pi should estimate: Pi realtime clock - this phone's mono clock."""
        return time.time_ns() - self.now_mono()

    def stats(self):
        s = self.last_pi_status
        return {'sent': dict(self.sent), 'received': dict(self.received),
                'last_pi_status': None if s is None else {'rtk': s.rtk, 'sats': s.sats},
                'map_epoch': self.epoch, 'expected_offset_ns': self.expected_offset_ns()}


def _window(text):
    if text is None:
        return None
    start, length = (float(v) for v in text.split(':'))
    return (start, length)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--duration', type=float, default=None, help='seconds (default: forever)')
    ap.add_argument('--rate', type=float, default=10.0, help='pose rate (Hz)')
    ap.add_argument('--obstacles-rate', type=float, default=2.0)
    ap.add_argument('--markers-rate', type=float, default=2.0)
    ap.add_argument('--speed', type=float, default=0.3, help='m/s')
    ap.add_argument('--yaw-rate', type=float, default=3.0, help='deg/s, clockwise')
    ap.add_argument('--heading-offset', type=float, default=90.0,
                    help='true heading of the local forward axis (deg)')
    ap.add_argument('--clock-offset', type=float, default=0.0,
                    help='shift the phone mono clock by this many seconds')
    ap.add_argument('--map-reset-at', type=float, default=None, help='send map_reset after N s')
    ap.add_argument('--tracking-loss', default=None, metavar='START:LEN',
                    help='tracking false for LEN s from START s')
    ap.add_argument('--silence', default=None, metavar='START:LEN',
                    help='publish and answer nothing for LEN s from START s '
                         '(phone_bridge reports disconnected after 3 s)')
    ap.add_argument('--no-compass', action='store_true')
    ap.add_argument('--quiet', action='store_true')
    a = ap.parse_args(argv)
    rclpy.init()
    phone = DummyPhone(duration=a.duration, rate_hz=a.rate, obstacles_hz=a.obstacles_rate,
                       markers_hz=a.markers_rate, speed_mps=a.speed, yaw_rate_dps=a.yaw_rate,
                       heading_offset_deg=a.heading_offset, clock_offset_s=a.clock_offset,
                       map_reset_at=a.map_reset_at, tracking_loss=_window(a.tracking_loss),
                       silence=_window(a.silence), no_compass=a.no_compass, verbose=not a.quiet)
    try:
        while rclpy.ok() and not phone.done:
            rclpy.spin_once(phone, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    print(json.dumps(phone.stats(), ensure_ascii=False, indent=1))
    phone.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
