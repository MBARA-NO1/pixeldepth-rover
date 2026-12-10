"""phone_bridge + dummy_phone end to end, in one process (9, item 2; spec v0.8: ROS 2 only)."""
import math
import threading
import time

import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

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
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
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
    bridge = PhoneBridge(parameter_overrides=[Parameter('stats_period_s', value=0.0)])
    rec = Recorder()
    ex = MultiThreadedExecutor()
    ex.add_node(bridge)
    ex.add_node(rec)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    wait_for(lambda: rec.msgs['phone/connected'])   # latched startup "disconnected"

    phones = []

    def run_phone(**kwargs):
        phone = DummyPhone(verbose=False, **kwargs)
        phones.append(phone)
        ex.add_node(phone)
        wait_for(lambda: phone.done, timeout=kwargs.get('duration', 5.0) + 5.0)
        time.sleep(0.5)
        return phone

    yield bridge, rec, run_phone
    ex.shutdown()
    spin.join(timeout=5)
    for n in (bridge, rec, *phones):
        n.destroy_node()
    rclpy.shutdown()


def test_stream_epoch_and_time_sync(system):
    bridge, rec, run_phone = system
    rec.pi_status = PiStatus(rtk='fixed', h_acc_m=0.014, sats=24, heading_source='phone_compass',
                             mapped_obstacles=-1, mapped_markers=3)
    # 6 s: time sync is valid after 3 samples; map reset at 4.5 s; tracking lost 2.0-2.6 s
    phone = run_phone(duration=6.0, map_reset_at=4.5, tracking_loss=(2.0, 0.6))
    stats = phone.stats()
    m = rec.msgs

    assert stats['received']['time_sync_req'] >= 5
    assert stats['sent']['time_sync_resp'] >= 5
    # the phone reads /pi/status directly
    assert stats['last_pi_status'] == {'rtk': 'fixed', 'sats': 24}

    # hello (latched), connected true while the phone answers
    assert m['phone/hello'][-1][1].device == 'dummy_phone'
    assert math.isclose(m['phone/hello'][-1][1].mount_height_m, 0.40)
    assert [b.data for _, b in m['phone/connected']][:2] == [False, True]

    # pose: only while tracking (about 10 Hz * 6 s minus 0.6 s)
    n_pose, n_compass = len(m['phone/pose']), len(m['phone/compass_heading'])
    assert stats['sent']['pose'] == n_pose and stats['sent']['compass_heading'] == n_compass
    assert 40 <= n_pose < n_compass
    assert any(not c.tracking and math.isnan(c.vio_yaw_deg) for _, c in m['phone/compass_heading'])
    assert len(m['phone/ground']) == n_pose
    p = m['phone/pose'][5][1]
    assert p.header.frame_id == 'phone_map' and math.isclose(p.pose.position.z, 0.40)
    # the dummy turns right (clockwise) -> ROS yaw negative, y (left) negative
    _, mid_pose = m['phone/pose'][len(m['phone/pose']) // 2]
    yaw_ros = 2 * math.atan2(mid_pose.pose.orientation.z, mid_pose.pose.orientation.w)
    assert yaw_ros < 0 and mid_pose.pose.position.y < 0 and mid_pose.pose.position.x > 0

    # compass of the same frame: true heading - vio yaw = heading offset (90 deg)
    c = next(c for _, c in m['phone/compass_heading'] if c.tracking and c.phone.time_synced)
    assert math.isclose((c.true_heading_deg - c.vio_yaw_deg) % 360, 90.0, abs_tol=0.01)
    assert c.status == 3

    # time sync: offset close to the truth on localhost; once the phone has it, its stamps are
    # the observation time on the Pi clock (about LAG_NS before the message arrives)
    offs = [o for _, o in m['phone/time_offset'] if o.valid]
    assert offs, 'time offset never became valid'
    assert abs(offs[-1].offset_ns - stats['expected_offset_ns']) < 5_000_000
    assert offs[-1].spread_ns < 10_000_000
    synced = [(t, c) for t, c in m['phone/compass_heading'] if c.phone.time_synced]
    assert synced and not m['phone/compass_heading'][0][1].phone.time_synced
    rx_ns, cs = synced[-1]
    stamp_ns = cs.header.stamp.sec * 1_000_000_000 + cs.header.stamp.nanosec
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
    assert epochs[0] == (0, 'hello') and epochs[-1] == (1, 'map_reset_by_user')
    assert m['phone/obstacles'][-1][1].phone.map_epoch == 1


def test_silent_phone_times_out_and_comes_back(system):
    bridge, rec, run_phone = system
    # silent 4.5-8.5 s: phone_bridge reports disconnected after 3 s, connected again afterwards
    run_phone(duration=11.0, silence=(4.5, 4.0))
    states = [b.data for _, b in rec.msgs['phone/connected']]
    assert states == [False, True, False, True]   # startup, answering, timeout, answering again
    # the offset was valid before the silence and is estimated from scratch after it
    valid = [o.valid for _, o in rec.msgs['phone/time_offset']]
    first_valid = valid.index(True)
    assert False in valid[first_valid:]
