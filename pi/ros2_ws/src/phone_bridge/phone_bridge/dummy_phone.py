"""Dummy phone client (PHONE_PI_INTERFACE.md 9, item 2): talks to phone_bridge like the Pixel 6a app.

Sends hello, pose (10 Hz), obstacles (2 Hz) and markers (2 Hz) in the shape of the spec's JSON
examples, answers time_sync_req at once and reconnects 1 -> 2 -> 4 ... (max 10) s after a
disconnect. The vehicle drives a slow right-hand curve from the local map origin; obstacles and one
ArUco marker (id 17) sit at fixed local positions. Scenario options inject the events the Pi has
to handle (map reset, tracking loss, silence, no compass).

Needs only Python and websockets (no ROS), so it also runs on a PC:
    ros2 run phone_bridge dummy_phone --url ws://127.0.0.1:8765/phone --duration 20
"""
import argparse
import asyncio
import collections
import json
import math
import time

import websockets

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


class DummyPhone:

    def __init__(self, url, duration=None, rate_hz=10.0, obstacles_hz=2.0, markers_hz=2.0,
                 speed_mps=0.3, yaw_rate_dps=3.0, heading_offset_deg=90.0, clock_offset_s=0.0,
                 map_reset_at=None, tracking_loss=None, silence=None, no_compass=False,
                 verbose=True):
        self.url = url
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
        self.connections = 0
        self._t0 = None
        self._map_reset_done = False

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
                  'config': {'mount_height_m': 0.40, 'map_cell_m': 0.10,
                             'aruco_dictionary': 'DICT_7X7_1000', 'aruco_side_m': 0.20,
                             'max_mapping_range_m': RANGE_M},
                  'x_future_field': 'ignored by the Pi'})   # forward compatibility (2)
        return m

    def pose(self, seq):
        m = self._common('pose', seq)
        tracking = self.tracking()
        m['arcore_ts_ns'] = m['t_mono_ns'] - 12_345   # raw ARCore value; not used by the Pi
        m['t_source'] = 'arcore'
        m['tracking'] = tracking
        m['local'] = ({'x_m': round(self.x, 4), 'forward_m': round(self.fwd, 4),
                       'height_m': 0.40, 'yaw_deg': round(self.yaw, 3)} if tracking else None)
        true = (self.heading_offset + self.yaw) % 360.0
        m['compass'] = None if self.no_compass else {
            'true_heading_deg': round(true, 2), 'magnetic_heading_deg': round((true + 7.5) % 360, 2),
            'declination_deg': -7.5, 'accuracy_deg': 10.0, 'status': 3, 'pitch_deg': -15.0}
        m['ground'] = ({'fit_valid': True, 'camera_height_m': 0.41, 'slope_deg': 1.2,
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

    # ---- connection ----

    async def run(self):
        """Connect, stream, reconnect with backoff (2) until `duration` is over. Returns stats."""
        self._t0 = time.monotonic()
        backoff = 1.0
        while not self._done():
            try:
                async with websockets.connect(self.url, open_timeout=5, close_timeout=2,
                                              ping_interval=None) as ws:
                    self.connections += 1
                    backoff = 1.0
                    self.log(f'connected to {self.url}')
                    await self._session(ws)
                    if self._done():
                        break
            except (OSError, asyncio.TimeoutError, websockets.WebSocketException) as e:
                self.log(f'connection failed/lost: {type(e).__name__}: {e}')
            if self._done():
                break
            wait = backoff if self.duration is None else min(
                backoff, max(0.0, self.duration - self.elapsed()))
            self.log(f'reconnect in {wait:.0f} s')
            await asyncio.sleep(wait)
            backoff = min(backoff * 2, 10.0)
        return self.stats()

    def _done(self):
        return self.duration is not None and self.elapsed() >= self.duration

    async def _send(self, ws, msg):
        await ws.send(json.dumps(msg))
        self.sent[msg['type']] += 1

    async def _session(self, ws):
        seq = 0
        await self._send(ws, self.hello(seq))
        await self._send(ws, {'v': 1, 'type': 'x_future_type', 'note': 'must be ignored'})
        rx = asyncio.ensure_future(self._receiver(ws))
        tick = 0
        period = 1.0 / self.rate_hz
        next_t = time.monotonic()
        last = time.monotonic()
        was_silent = False
        try:
            while not self._done():
                next_t += period
                await asyncio.sleep(max(0.0, next_t - time.monotonic()))
                if rx.done():
                    rx.result()   # re-raise ConnectionClosed
                    return
                now = time.monotonic()
                self.step(now - last)
                last = now
                tick += 1
                if self._in(self.silence):
                    if not was_silent:
                        self.log('silent (sending nothing)')
                    was_silent = True
                    continue
                if was_silent:
                    self.log('talking again')
                    was_silent = False
                if (self.map_reset_at is not None and not self._map_reset_done
                        and self.elapsed() >= self.map_reset_at):
                    self._map_reset_done = True
                    self.reset_map()
                    seq += 1
                    await self._send(ws, {**self._common('map_reset', seq, lag_ns=0),
                                          'reason': 'map_reset_by_user'})
                    self.log(f'map_reset -> epoch {self.epoch}')
                seq += 1
                await self._send(ws, self.pose(seq))
                if tick % self.obstacles_every == 0:
                    seq += 1
                    await self._send(ws, self.obstacles(seq))
                if tick % self.markers_every == 0:
                    m = self.markers(seq + 1)
                    if m is not None:
                        seq += 1
                        await self._send(ws, m)
        finally:
            rx.cancel()

    async def _receiver(self, ws):
        async for text in ws:
            msg = json.loads(text)
            kind = msg.get('type')
            self.received[kind] += 1
            if kind == 'time_sync_req':
                if self._in(self.silence):
                    continue
                await ws.send(json.dumps({
                    'v': 1, 'type': 'time_sync_resp', 'id': msg['id'], 'pi_t1_ns': msg['pi_t1_ns'],
                    'phone_mono_ns': self.now_mono(), 'phone_unix_ms': time.time_ns() // 1_000_000}))
                self.sent['time_sync_resp'] += 1
            elif kind == 'pi_status':
                if self.last_pi_status is None:
                    self.log(f'pi_status {msg}')
                self.last_pi_status = msg

    def expected_offset_ns(self):
        """What the Pi should estimate: Pi realtime clock - this phone's mono clock."""
        return time.time_ns() - self.now_mono()

    def stats(self):
        return {'connections': self.connections, 'sent': dict(self.sent),
                'received': dict(self.received), 'last_pi_status': self.last_pi_status,
                'map_epoch': self.epoch, 'expected_offset_ns': self.expected_offset_ns()}


def _window(text):
    if text is None:
        return None
    start, length = (float(v) for v in text.split(':'))
    return (start, length)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--url', default='ws://127.0.0.1:8765/phone')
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
                    help='send nothing for LEN s from START s (Pi should time out after 3 s)')
    ap.add_argument('--no-compass', action='store_true')
    ap.add_argument('--quiet', action='store_true')
    a = ap.parse_args(argv)
    phone = DummyPhone(a.url, duration=a.duration, rate_hz=a.rate, obstacles_hz=a.obstacles_rate,
                       markers_hz=a.markers_rate, speed_mps=a.speed, yaw_rate_dps=a.yaw_rate,
                       heading_offset_deg=a.heading_offset, clock_offset_s=a.clock_offset,
                       map_reset_at=a.map_reset_at, tracking_loss=_window(a.tracking_loss),
                       silence=_window(a.silence), no_compass=a.no_compass, verbose=not a.quiet)
    try:
        stats = asyncio.run(phone.run())
    except KeyboardInterrupt:
        stats = phone.stats()
    print(json.dumps(stats, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
