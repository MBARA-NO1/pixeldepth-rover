"""phone_bridge + dummy_phone end to end, in one process over localhost (9, item 2)."""
import asyncio
import math
import threading
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
import websockets

from geometry_msgs.msg import PoseStamped
from phone_interfaces.msg import (CompassHeading, GroundEstimate, MapEpoch, MarkerArray,
                                  ObstacleArray, PhoneHello, PiStatus, TimeOffset)

from phone_bridge.bridge_node import PhoneBridge
from phone_bridge.dummy_phone import LAG_NS, DummyPhone

TOPICS = {
    'phone/pose': PoseStamped, 'phone/compass_heading': CompassHeading,
    'phone/ground': GroundEstimate, 'phone/obstacles': ObstacleArray,
    'phone/markers': MarkerArray, 'phone/time_offset': TimeOffset,
    'phone/hello': PhoneHello, 'phone/map_epoch': MapEpoch, 'phone/connected': Bool,
}
LATCHED = ('phone/hello', 'phone/map_epoch', 'phone/connected')


class Recorder(Node):
    def __init__(self):
        super().__init__('phone_bridge_test_recorder')
        self.msgs = {t: [] for t in TOPICS}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        for topic, typ in TOPICS.items():
            self.create_subscription(
                typ, topic, lambda m, t=topic: self.msgs[t].append((time.time_ns(), m)),
                latched if topic in LATCHED else 10)
        self.pi_status_pub = self.create_publisher(PiStatus, 'pi/status', 10)
        self.pi_status = None   # republished at 2 Hz, like geo_mapper would
        self.create_timer(0.5, lambda: self.pi_status and self.pi_status_pub.publish(self.pi_status))


def wait_for(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while not cond():
        assert time.monotonic() < end, 'timed out'
        time.sleep(0.05)


@pytest.fixture
def system():
    rclpy.init()
    bridge = PhoneBridge(parameter_overrides=[
        Parameter('port', value=0), Parameter('host', value='127.0.0.1'),
        Parameter('stats_period_s', value=0.0)])
    bridge.start()
    rec = Recorder()
    ex = SingleThreadedExecutor()
    ex.add_node(bridge)
    ex.add_node(rec)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    # discovery: the latched startup "disconnected" arrives once the recorder is matched
    wait_for(lambda: rec.msgs['phone/connected'])
    wait_for(lambda: bridge.count_subscribers('phone/pose') >= 1
             and bridge.count_publishers('pi/status') >= 1)
    yield bridge, rec, f'ws://127.0.0.1:{bridge.bound_port}/phone'
    bridge.stop()
    ex.shutdown()
    spin.join(timeout=5)
    # destroy explicitly: a leftover latched publisher would leak into the next test
    bridge.destroy_node()
    rec.destroy_node()
    rclpy.shutdown()


def test_stream_conversion_epoch_and_time_sync(system):
    bridge, rec, url = system
    rec.pi_status = (PiStatus(rtk='fixed', h_acc_m=0.014, sats=24,
                                       heading_source='phone_compass', mapped_obstacles=-1,
                                       mapped_markers=3))
    time.sleep(0.6)
    # 6 s: time sync is valid after 3 samples; map reset at 4.5 s; tracking lost 2.0-2.6 s
    phone = DummyPhone(url, duration=6.0, map_reset_at=4.5, tracking_loss=(2.0, 0.6),
                       verbose=False)
    stats = asyncio.run(phone.run())
    time.sleep(0.5)
    m = rec.msgs

    assert stats['connections'] == 1
    assert stats['received']['time_sync_req'] >= 5
    # pi_status forwards /pi/status; -1 means null
    st = stats['last_pi_status']
    assert st['rtk'] == 'fixed' and st['sats'] == 24 and st['mapped_obstacles'] is None
    assert st['mapped_markers'] == 3 and math.isclose(st['h_acc_m'], 0.014)

    # hello (latched), connected true then false after the phone closed
    assert m['phone/hello'][-1][1].device == 'dummy_phone'
    assert math.isclose(m['phone/hello'][-1][1].mount_height_m, 0.40)
    assert [b.data for _, b in m['phone/connected']][-2:] == [True, False]

    # pose: only while tracking (about 10 Hz * 6 s minus 0.6 s)
    n_pose, n_compass = len(m['phone/pose']), len(m['phone/compass_heading'])
    assert stats['sent']['pose'] == n_compass
    assert 40 <= n_pose < n_compass
    assert any(not c.tracking and math.isnan(c.vio_yaw_deg) for _, c in m['phone/compass_heading'])
    assert len(m['phone/ground']) == n_pose
    p = m['phone/pose'][5][1]
    assert p.header.frame_id == 'phone_map' and math.isclose(p.pose.position.z, 0.40)
    # the dummy turns right (clockwise) -> ROS yaw negative, y (left) negative
    _, last_pose = m['phone/pose'][len(m['phone/pose']) // 2]
    yaw_ros = 2 * math.atan2(last_pose.pose.orientation.z, last_pose.pose.orientation.w)
    assert yaw_ros < 0 and last_pose.pose.position.y < 0 and last_pose.pose.position.x > 0

    # compass of the same frame: true heading - vio yaw = heading offset (90 deg)
    c = next(c for _, c in m['phone/compass_heading'] if c.tracking and c.phone.time_synced)
    assert math.isclose((c.true_heading_deg - c.vio_yaw_deg) % 360, 90.0, abs_tol=0.01)
    assert c.status == 3

    # time sync: offset close to the truth on localhost, stamps = observation time on the Pi clock
    offs = [o for _, o in m['phone/time_offset'] if o.valid]
    assert offs, 'time offset never became valid'
    assert abs(offs[-1].offset_ns - stats['expected_offset_ns']) < 5_000_000
    assert offs[-1].spread_ns < 10_000_000
    rx_ns, synced = next((t, p) for t, p in m['phone/pose']
                         if p.header.stamp.sec and _stamp_synced(m, p))
    stamp_ns = synced.header.stamp.sec * 1_000_000_000 + synced.header.stamp.nanosec
    assert abs((rx_ns - stamp_ns) - LAG_NS) < 50_000_000

    # obstacles: REP-103 conversion of the scene obstacle at x -1.00, forward 2.50 (in view at start)
    obs = [o for _, o in m['phone/obstacles']]
    assert len(obs) >= 8
    seen = [ob for arr in obs for ob in arr.obstacles]
    assert any(math.isclose(ob.position.x, 2.50) and math.isclose(ob.position.y, 1.00)
               and math.isclose(ob.width_m, 0.40) and math.isclose(ob.length_m, 0.30)
               and ob.cells == 12 and ob.position.z == 0.0
               for ob in seen)

    # markers: id 17 at x 3.10, y 0.50, z 0.02
    mk = [mm for _, arr in m['phone/markers'] for mm in arr.markers]
    assert mk and all(mm.id == 17 for mm in mk)
    assert math.isclose(mk[0].position.x, 3.10) and math.isclose(mk[0].position.y, 0.50)
    assert math.isclose(mk[0].position.z, 0.02)

    # map_epoch: 0 from hello, then 1 from map_reset; observations after that carry epoch 1
    epochs = [(e.map_epoch, e.reason) for _, e in m['phone/map_epoch']]
    assert epochs[-1] == (1, 'map_reset_by_user')
    assert m['phone/obstacles'][-1][1].phone.map_epoch == 1


def _stamp_synced(m, pose):
    """The CompassHeading sent with this pose says whether its stamp is synced."""
    for _, c in m['phone/compass_heading']:
        if c.header.stamp == pose.header.stamp:
            return c.phone.time_synced
    return False


def test_silent_phone_times_out_and_reconnects(system):
    bridge, rec, url = system
    # silent 1.0-5.0 s: the bridge closes after 3 s, the phone reconnects (1 s backoff)
    phone = DummyPhone(url, duration=8.0, silence=(1.0, 4.0), verbose=False)
    stats = asyncio.run(phone.run())
    time.sleep(0.5)
    states = [b.data for _, b in rec.msgs['phone/connected']]
    assert stats['connections'] == 2
    assert states == [False, True, False, True, False]   # startup, 1st, timeout, 2nd, end
    assert len(rec.msgs['phone/hello']) >= 1


def test_wrong_path_rejected_and_bad_messages_ignored(system):
    bridge, rec, url = system

    async def scenario():
        async with websockets.connect(url.replace('/phone', '/other')) as ws:
            with pytest.raises(websockets.ConnectionClosed) as e:
                await ws.recv()
            assert e.value.code == 1008
        async with websockets.connect(url) as ws:
            await ws.send('not json')
            await ws.send('[1, 2]')
            await ws.send('{"v": 1, "type": "pose"}')   # common fields missing
            await ws.send('{"v": 1, "type": "obstacles", "seq": 1, "t_unix_ms": 0, '
                          '"t_mono_ns": 0, "map_epoch": 0, "camera": null, "items": []}')
            await ws.send(b'\x00\x01')
            await ws.send('{"v": 1, "type": "pose", "seq": 2, "t_unix_ms": 0, "t_mono_ns": 0, '
                          '"map_epoch": 0, "tracking": true, '
                          '"local": {"x_m": 1.0, "forward_m": 2.0, "height_m": 0.4, '
                          '"yaw_deg": 0.0}, "compass": null, "ground": null}')
            await asyncio.sleep(0.5)

    asyncio.run(scenario())
    time.sleep(0.3)
    poses = rec.msgs['phone/pose']
    assert len(poses) == 1   # the server survived the bad ones and handled the good one
    assert poses[0][1].pose.position.x == 2.0 and poses[0][1].pose.position.y == -1.0
    assert rec.msgs['phone/obstacles'] == []
