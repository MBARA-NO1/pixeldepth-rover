"""phone_bridge: WebSocket server for the phone (PHONE_PI_INTERFACE.md, protocol v1).

The phone connects to ws://<pi>:8765/phone and streams hello / pose / obstacles / markers /
map_reset. This node publishes them as ROS 2 messages, runs the time sync (section 5) and sends
pi_status to the phone.

Threads: rclpy spins in the main thread; the WebSocket server runs in its own asyncio thread and
publishes from there. The only state shared between the two is the latest /pi/status message.

Published (relative names; /phone/... in the root namespace):
  phone/pose             geometry_msgs/PoseStamped        phone_map, only while tracking
  phone/compass_heading  phone_interfaces/CompassHeading
  phone/ground           phone_interfaces/GroundEstimate
  phone/obstacles        phone_interfaces/ObstacleArray
  phone/markers          phone_interfaces/MarkerArray
  phone/time_offset      phone_interfaces/TimeOffset      after every time_sync_resp
  phone/hello            phone_interfaces/PhoneHello      latched
  phone/map_epoch        phone_interfaces/MapEpoch        latched, on change
  phone/connected        std_msgs/Bool                    latched, on change
Subscribed:
  pi/status              phone_interfaces/PiStatus        forwarded to the phone as pi_status
"""
import asyncio
import collections
import json
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Header
import websockets

from geometry_msgs.msg import PoseStamped
from phone_interfaces.msg import (CompassHeading, GroundEstimate, MapEpoch, MarkerArray,
                                  ObstacleArray, PhoneHello, PiStatus, TimeOffset)

from . import convert
from .protocol import (OBSERVATION_TYPES, PROTOCOL_VERSION, RTK_VALUES, TimeSyncEstimator,
                       json_num, missing_common_fields)

CLOSE_TIMEOUT = 4000   # private close codes (4000-4999)
CLOSE_REPLACED = 4001


def request_path(ws):
    """Request path of a server connection, for both websockets APIs (legacy <=13, new >=13)."""
    req = getattr(ws, 'request', None)
    path = getattr(req, 'path', None) if req is not None else None
    if path is None:
        path = getattr(ws, 'path', '') or ''
    return path.split('?', 1)[0]


class PhoneBridge(Node):

    def __init__(self, **kwargs):
        super().__init__('phone_bridge', **kwargs)
        p = self.declare_parameter
        self._host = p('host', '0.0.0.0').value
        self._port = p('port', 8765).value
        self._path = p('path', '/phone').value
        self._frame_id = p('frame_id', 'phone_map').value
        self._rx_timeout_s = p('rx_timeout_s', 3.0).value
        self._time_sync_period_s = p('time_sync_period_s', 1.0).value
        self._pi_status_period_s = p('pi_status_period_s', 1.0).value
        self._pi_status_max_age_s = p('pi_status_max_age_s', 3.0).value
        self._stats_period_s = p('stats_period_s', 10.0).value
        sync_window = p('time_sync_window', 30).value
        sync_best = p('time_sync_best', 5).value
        # 6.4: RTK antenna -> camera offset (vehicle forward, right, up; m). Used by geo_mapper.
        self.antenna_to_camera = list(p('antenna_to_camera', [0.0, 0.0, 0.0]).value)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self._pub_pose = self.create_publisher(PoseStamped, 'phone/pose', 10)
        self._pub_compass = self.create_publisher(CompassHeading, 'phone/compass_heading', 10)
        self._pub_ground = self.create_publisher(GroundEstimate, 'phone/ground', 10)
        self._pub_obstacles = self.create_publisher(ObstacleArray, 'phone/obstacles', 10)
        self._pub_markers = self.create_publisher(MarkerArray, 'phone/markers', 10)
        self._pub_offset = self.create_publisher(TimeOffset, 'phone/time_offset', 10)
        self._pub_hello = self.create_publisher(PhoneHello, 'phone/hello', latched)
        self._pub_epoch = self.create_publisher(MapEpoch, 'phone/map_epoch', latched)
        self._pub_connected = self.create_publisher(Bool, 'phone/connected', latched)
        self.create_subscription(PiStatus, 'pi/status', self._on_pi_status, 10)

        self._pi_status = None   # (PiStatus, time.monotonic()) - written by the rclpy thread

        # Everything below is used only in the asyncio thread.
        self._sync = TimeSyncEstimator(window=sync_window, best=sync_best)
        self._ws = None              # the current phone connection
        self._connected = None
        self._map_epoch = None
        self._last_seq = None
        self._last_rx = 0.0
        self._counts = collections.Counter()
        self._stats_t0 = time.monotonic()
        self._warned_version = False

        self._loop = None
        self._stop_event = None
        self._thread = None
        self._ready = threading.Event()
        self._start_error = None
        self.bound_port = None

        self._publish_connected(False, 'startup')

    # ---- lifetime ----

    def start(self):
        """Start the WebSocket server thread; raises if the port cannot be bound."""
        self._thread = threading.Thread(target=lambda: asyncio.run(self._serve()),
                                        name='phone_bridge_ws', daemon=True)
        self._thread.start()
        self._ready.wait()
        if self._start_error is not None:
            raise self._start_error

    def stop(self):
        if self._loop is not None and self._stop_event is not None:
            self._loop.call_soon_threadsafe(self._stop_event.set)
        if self._thread is not None:
            self._thread.join(timeout=10.0)

    async def _serve(self):
        self._loop = asyncio.get_running_loop()
        self._stop_event = asyncio.Event()
        try:
            # ping_interval=None: liveness is the 3 s receive timeout of the spec (section 2).
            server = await websockets.serve(self._handle, self._host, self._port,
                                            ping_interval=None, close_timeout=2)
        except OSError as e:
            self.get_logger().error(f'cannot listen on {self._host}:{self._port}: {e}')
            self._start_error = e
            self._ready.set()
            return
        self.bound_port = server.sockets[0].getsockname()[1]
        self.get_logger().info(
            f'listening on ws://{self._host}:{self.bound_port}{self._path} '
            f'(websockets {websockets.__version__})')
        self._ready.set()
        stats = asyncio.ensure_future(self._stats_loop())
        try:
            await self._stop_event.wait()
        finally:
            stats.cancel()
            server.close()
            await server.wait_closed()

    # ---- connection ----

    async def _handle(self, ws):
        peer = ws.remote_address
        path = request_path(ws)
        if path != self._path:
            self.get_logger().warning(f'{peer}: unknown path {path!r}, closing')
            await ws.close(1008, 'unknown path')
            return
        old = self._ws
        if old is not None:
            self.get_logger().warning(f'new phone connection {peer} replaces {old.remote_address}')
            asyncio.ensure_future(old.close(CLOSE_REPLACED, 'replaced by a new connection'))
        self._ws = ws
        self._sync.reset()   # the new peer may be a different phone, or a rebooted one
        self._last_seq = None
        self._last_rx = self._stats_t0 = time.monotonic()
        self._counts.clear()
        self._publish_connected(True, f'{peer}')
        tasks = [asyncio.ensure_future(c) for c in
                 (self._time_sync_loop(ws), self._pi_status_loop(ws), self._watchdog(ws))]
        reason = 'closed by phone'
        try:
            async for text in ws:
                rx_ns = time.time_ns()
                if self._ws is not ws:
                    break
                self._last_rx = time.monotonic()
                self._on_text(text, rx_ns)
        except websockets.ConnectionClosed as e:
            reason = f'connection lost ({e})'
        except Exception as e:  # never let one bad message kill the server
            self.get_logger().error(f'{peer}: {type(e).__name__}: {e}')
            reason = 'error'
        finally:
            for t in tasks:
                t.cancel()
            if self._ws is ws:
                self._ws = None
                self._publish_connected(False, f'{peer} {reason}')

    async def _watchdog(self, ws):
        """Section 2: no message for rx_timeout_s -> the phone is disconnected."""
        while True:
            await asyncio.sleep(0.2)
            silent = time.monotonic() - self._last_rx
            if silent > self._rx_timeout_s:
                if self._ws is ws:
                    self._ws = None
                    self._publish_connected(
                        False, f'{ws.remote_address} silent for {silent:.1f} s')
                await ws.close(CLOSE_TIMEOUT, 'receive timeout')
                return

    async def _time_sync_loop(self, ws):
        sync_id = 0
        while True:
            sync_id += 1
            await ws.send(json.dumps({'v': PROTOCOL_VERSION, 'type': 'time_sync_req',
                                      'id': sync_id, 'pi_t1_ns': time.time_ns()}))
            await asyncio.sleep(self._time_sync_period_s)

    async def _pi_status_loop(self, ws):
        while True:
            await ws.send(json.dumps(self._pi_status_json()))
            await asyncio.sleep(self._pi_status_period_s)

    def _pi_status_json(self):
        latest = self._pi_status
        if latest is None or time.monotonic() - latest[1] > self._pi_status_max_age_s:
            return {'v': PROTOCOL_VERSION, 'type': 'pi_status', 'rtk': 'none', 'h_acc_m': None,
                    'sats': None, 'heading_source': 'phone_compass',
                    'mapped_obstacles': None, 'mapped_markers': None}
        s = latest[0]

        def opt(i):
            return None if i < 0 else int(i)

        return {'v': PROTOCOL_VERSION, 'type': 'pi_status',
                'rtk': s.rtk if s.rtk in RTK_VALUES else 'none',
                'h_acc_m': json_num(s.h_acc_m), 'sats': opt(s.sats),
                'heading_source': s.heading_source or None,
                'mapped_obstacles': opt(s.mapped_obstacles),
                'mapped_markers': opt(s.mapped_markers)}

    def _on_pi_status(self, msg):
        self._pi_status = (msg, time.monotonic())

    # ---- incoming messages ----

    def _on_text(self, text, rx_ns):
        log = self.get_logger()
        if not isinstance(text, str):
            log.warning('binary frame ignored (protocol uses text frames)', throttle_duration_sec=5.0)
            return
        try:
            msg = json.loads(text)
        except ValueError:
            log.warning(f'invalid JSON ignored: {text[:120]!r}', throttle_duration_sec=5.0)
            return
        if not isinstance(msg, dict):
            log.warning(f'non-object JSON ignored: {text[:120]!r}', throttle_duration_sec=5.0)
            return
        kind = msg.get('type')
        self._counts[kind] += 1
        try:
            if kind == 'time_sync_resp':
                self._on_time_sync(msg, rx_ns)
                return
            if kind not in OBSERVATION_TYPES:
                return   # section 2: unknown types are ignored
            missing = missing_common_fields(msg)
            if missing:
                log.warning(f'{kind} without {missing} dropped', throttle_duration_sec=5.0)
                return
            if msg['v'] != PROTOCOL_VERSION and not self._warned_version:
                self._warned_version = True
                log.warning(f'phone speaks protocol v{msg["v"]}, this bridge v{PROTOCOL_VERSION}')
            self._check_seq(msg)
            self._update_epoch(msg, kind)
            getattr(self, f'_on_{kind}')(msg, rx_ns)
        except (KeyError, TypeError, ValueError, AttributeError) as e:
            self._counts['malformed'] += 1
            log.warning(f'malformed {kind} dropped: {type(e).__name__}: {e}',
                        throttle_duration_sec=5.0)

    def _check_seq(self, msg):
        seq = int(msg['seq'])
        if self._last_seq is not None and seq != self._last_seq + 1:
            self.get_logger().warning(f'seq jump {self._last_seq} -> {seq}',
                                      throttle_duration_sec=5.0)
        self._last_seq = seq

    def _update_epoch(self, msg, kind):
        """4.5: follow the last map_epoch of hello / map_reset (in either order). Observations only
        move it forward, so one late message of the old epoch does not flip it back."""
        epoch = int(msg['map_epoch'])
        if kind in ('hello', 'map_reset'):
            changed = epoch != self._map_epoch
            reason = msg.get('reason') or kind
        else:
            changed = self._map_epoch is None or epoch > self._map_epoch
            reason = 'observed'
        if not changed:
            return
        self.get_logger().info(f'map_epoch {self._map_epoch} -> {epoch} ({reason})')
        self._map_epoch = epoch
        self._pub_epoch.publish(MapEpoch(header=Header(stamp=self.get_clock().now().to_msg()),
                                         map_epoch=epoch, reason=str(reason)))

    def _stamps(self, msg, rx_ns):
        """(Header, PhoneStamp) for an observation: phone time on the Pi clock if synced."""
        t_pi = self._sync.to_pi_ns(int(msg['t_mono_ns']))
        header = Header(stamp=convert.ns_to_time(rx_ns if t_pi is None else t_pi),
                        frame_id=self._frame_id)
        return header, convert.phone_stamp(msg, t_pi is not None)

    def _on_hello(self, msg, rx_ns):
        header, stamp = self._stamps(msg, rx_ns)
        header.stamp = convert.ns_to_time(rx_ns)
        hello = convert.hello_msg(msg, header, stamp)
        self.get_logger().info(f'hello from {hello.device} app {hello.app_version}, '
                               f'config {hello.config_json}')
        self._pub_hello.publish(hello)

    def _on_pose(self, msg, rx_ns):
        header, stamp = self._stamps(msg, rx_ns)
        compass = convert.compass_msg(msg, header, stamp)
        pose = convert.pose_msg(msg, header)
        ground = convert.ground_msg(msg, header, stamp) if pose is not None else None
        if pose is not None:
            self._pub_pose.publish(pose)
        if ground is not None:
            self._pub_ground.publish(ground)
        if compass is not None:
            self._pub_compass.publish(compass)

    def _on_obstacles(self, msg, rx_ns):
        header, stamp = self._stamps(msg, rx_ns)
        self._pub_obstacles.publish(convert.obstacles_msg(msg, header, stamp))

    def _on_markers(self, msg, rx_ns):
        header, stamp = self._stamps(msg, rx_ns)
        self._pub_markers.publish(convert.markers_msg(msg, header, stamp))

    def _on_map_reset(self, msg, rx_ns):
        pass   # handled by _update_epoch

    def _on_time_sync(self, msg, rx_ns):
        if not self._sync.add(int(msg['pi_t1_ns']), rx_ns, int(msg['phone_mono_ns'])):
            return
        s = self._sync
        self._pub_offset.publish(TimeOffset(
            header=Header(stamp=convert.ns_to_time(rx_ns)), valid=s.valid,
            offset_ns=s.offset_ns or 0, rtt_ns=s.rtt_ns or 0, spread_ns=s.spread_ns or 0,
            samples_used=s.samples_used, samples_total=s.samples_total))

    # ---- status ----

    def _publish_connected(self, connected, detail):
        if connected == self._connected:
            return
        self._connected = connected
        self.get_logger().info(f'phone {"connected" if connected else "disconnected"}: {detail}')
        self._pub_connected.publish(Bool(data=connected))

    async def _stats_loop(self):
        if self._stats_period_s <= 0:
            return
        while True:
            await asyncio.sleep(self._stats_period_s)
            now = time.monotonic()
            dt, self._stats_t0 = now - self._stats_t0, now
            if self._ws is None or dt <= 0:
                self._counts.clear()
                continue
            rates = ', '.join(f'{k} {v / dt:.1f}/s' for k, v in sorted(
                self._counts.items(), key=lambda kv: str(kv[0])))
            s = self._sync
            sync = (f'offset {s.offset_ns / 1e6:+.1f} ms, spread {s.spread_ns / 1e6:.1f} ms, '
                    f'rtt {s.rtt_ns / 1e6:.1f} ms' if s.valid else 'offset --')
            self._counts.clear()
            self.get_logger().info(f'[epoch {self._map_epoch}] {rates} | {sync}')


def main(args=None):
    rclpy.init(args=args)
    node = PhoneBridge()
    try:
        node.start()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
