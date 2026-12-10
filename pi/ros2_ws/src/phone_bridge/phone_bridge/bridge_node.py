"""phone_bridge: time sync and liveness for the phone (PHONE_PI_INTERFACE.md v0.8).

Since v0.8 the phone is a ROS 2 node itself (jros2 / Fast-DDS) and publishes /phone/pose,
/phone/obstacles ... directly. This node only does what needs the Pi clock:

  - sends /phone/time_sync_req at 1 Hz, estimates the clock offset from the answers (section 5)
    and publishes it on /phone/time_offset; the phone stamps its messages with it
  - publishes /phone/connected: true while answers arrive, false after rx_timeout_s without one
  - logs the rates of the phone topics every stats_period_s

Published (relative names; /phone/... in the root namespace):
  phone/time_sync_req    phone_interfaces/TimeSyncRequest   time_sync_period_s
  phone/time_offset      phone_interfaces/TimeOffset        after every accepted answer
  phone/connected        std_msgs/Bool                      latched, on change
Subscribed:
  phone/time_sync_resp   phone_interfaces/TimeSyncResponse
  phone/hello            phone_interfaces/PhoneHello        latched, logged
  phone/map_epoch        phone_interfaces/MapEpoch          latched, logged
  phone/pose, compass_heading, ground, obstacles, markers   counted for the stats line
"""
import collections
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Header

from geometry_msgs.msg import PoseStamped
from phone_interfaces.msg import (CompassHeading, GroundEstimate, MapEpoch, MarkerArray,
                                  ObstacleArray, PhoneHello, TimeOffset, TimeSyncRequest,
                                  TimeSyncResponse)

from .convert import ns_to_time
from .protocol import TimeSyncEstimator

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)

COUNTED = {'pose': PoseStamped, 'compass_heading': CompassHeading, 'ground': GroundEstimate,
           'obstacles': ObstacleArray, 'markers': MarkerArray}


class PhoneBridge(Node):

    def __init__(self, **kwargs):
        super().__init__('phone_bridge', **kwargs)
        p = self.declare_parameter
        self._rx_timeout_s = p('rx_timeout_s', 3.0).value
        self._time_sync_period_s = p('time_sync_period_s', 1.0).value
        self._stats_period_s = p('stats_period_s', 10.0).value
        sync_window = p('time_sync_window', 30).value
        sync_best = p('time_sync_best', 5).value
        # 6.4: RTK antenna -> camera offset (vehicle forward, right, up; m). Used by geo_mapper.
        self.antenna_to_camera = list(p('antenna_to_camera', [0.0, 0.0, 0.0]).value)

        self._sync = TimeSyncEstimator(window=sync_window, best=sync_best)
        self._sync_id = 0
        self._connected = None
        self._last_rx = None   # time.monotonic() of the last time_sync_resp
        self._counts = collections.Counter()
        self._stats_t0 = time.monotonic()
        self._map_epoch = None

        self._pub_req = self.create_publisher(TimeSyncRequest, 'phone/time_sync_req', 10)
        self._pub_offset = self.create_publisher(TimeOffset, 'phone/time_offset', 10)
        self._pub_connected = self.create_publisher(Bool, 'phone/connected', LATCHED)
        self.create_subscription(TimeSyncResponse, 'phone/time_sync_resp', self._on_resp, 10)
        self.create_subscription(PhoneHello, 'phone/hello', self._on_hello, LATCHED)
        self.create_subscription(MapEpoch, 'phone/map_epoch', self._on_epoch, LATCHED)
        for name, typ in COUNTED.items():
            self.create_subscription(typ, f'phone/{name}',
                                     lambda _m, n=name: self._counts.update([n]), 10)

        self.create_timer(self._time_sync_period_s, self._send_req)
        self.create_timer(0.2, self._watchdog)
        if self._stats_period_s > 0:
            self.create_timer(self._stats_period_s, self._stats)
        self._publish_connected(False, 'startup')

    # ---- time sync ----

    def _send_req(self):
        self._sync_id = (self._sync_id + 1) & 0xFFFFFFFF
        self._pub_req.publish(TimeSyncRequest(id=self._sync_id, pi_t1_ns=time.time_ns()))

    def _on_resp(self, msg):
        rx_ns = time.time_ns()
        self._counts.update(['time_sync_resp'])
        self._last_rx = time.monotonic()
        self._publish_connected(True, 'time_sync_resp received')
        if not self._sync.add(int(msg.pi_t1_ns), rx_ns, int(msg.phone_mono_ns)):
            return
        s = self._sync
        self._pub_offset.publish(TimeOffset(
            header=Header(stamp=ns_to_time(rx_ns)), valid=s.valid,
            offset_ns=s.offset_ns or 0, rtt_ns=s.rtt_ns or 0, spread_ns=s.spread_ns or 0,
            samples_used=s.samples_used, samples_total=s.samples_total))

    # ---- liveness ----

    def _watchdog(self):
        if not self._connected or self._last_rx is None:
            return
        silent = time.monotonic() - self._last_rx
        if silent > self._rx_timeout_s:
            # the phone may come back as a different device or after a reboot: start over
            self._sync.reset()
            self._publish_connected(False, f'no time_sync_resp for {silent:.1f} s')

    def _publish_connected(self, connected, detail):
        if connected == self._connected:
            return
        self._connected = connected
        self.get_logger().info(f'phone {"connected" if connected else "disconnected"}: {detail}')
        self._pub_connected.publish(Bool(data=connected))

    # ---- logging ----

    def _on_hello(self, msg):
        self.get_logger().info(f'hello from {msg.device} app {msg.app_version}, '
                               f'config {msg.config_json}')

    def _on_epoch(self, msg):
        if msg.map_epoch != self._map_epoch:
            self.get_logger().info(f'map_epoch {self._map_epoch} -> {msg.map_epoch} ({msg.reason})')
            self._map_epoch = msg.map_epoch

    def _stats(self):
        now = time.monotonic()
        dt, self._stats_t0 = now - self._stats_t0, now
        counts, self._counts = self._counts, collections.Counter()
        if not self._connected or dt <= 0:
            return
        rates = ', '.join(f'{k} {v / dt:.1f}/s' for k, v in sorted(counts.items()))
        s = self._sync
        sync = (f'offset {s.offset_ns / 1e6:+.1f} ms, spread {s.spread_ns / 1e6:.1f} ms, '
                f'rtt {s.rtt_ns / 1e6:.1f} ms' if s.valid else 'offset --')
        self.get_logger().info(f'[epoch {self._map_epoch}] {rates} | {sync}')


def main(args=None):
    rclpy.init(args=args)
    node = PhoneBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
