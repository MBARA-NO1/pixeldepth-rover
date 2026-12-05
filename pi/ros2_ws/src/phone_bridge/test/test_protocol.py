import math

from phone_bridge.protocol import (TimeSyncEstimator, json_num, local_to_ros,
                                   phone_yaw_to_ros_rad, yaw_to_quaternion)


def test_local_to_ros_rep103():
    # phone x = right, forward -> ROS x = forward, y = left
    assert local_to_ros(0.12, 3.40, 0.40) == (3.40, -0.12, 0.40)


def test_yaw_clockwise_to_ccw():
    assert math.isclose(phone_yaw_to_ros_rad(90.0), -math.pi / 2)   # right turn = -90 deg in ROS
    _, _, z, w = yaw_to_quaternion(phone_yaw_to_ros_rad(90.0))
    assert math.isclose(2 * math.atan2(z, w), -math.pi / 2)


def test_json_num_null():
    assert json_num(float('nan')) is None
    assert json_num(None) is None
    assert json_num(1.5) == 1.5


def test_time_sync_uses_smallest_rtt():
    est = TimeSyncEstimator(window=10, best=3, min_samples=3)
    true_offset = 1_000_000_000
    assert not est.valid
    # symmetric paths: phone stamps at the midpoint -> exact offset
    for i, rtt in enumerate([4, 2, 3]):
        t1 = i * 1_000_000_000
        mid = t1 + rtt * 500_000
        est.add(t1, t1 + rtt * 1_000_000, mid - true_offset)
    assert est.valid and est.offset_ns == true_offset and est.spread_ns == 0
    assert est.rtt_ns == 2_000_000
    # a slow, asymmetric sample is not among the best 3 and does not move the estimate
    t1 = 10_000_000_000
    est.add(t1, t1 + 200_000_000, t1 + 190_000_000 - true_offset)
    assert est.offset_ns == true_offset
    assert est.to_pi_ns(5) == 5 + true_offset


def test_time_sync_rejects_bad_rtt():
    est = TimeSyncEstimator(max_rtt_ns=100)
    assert not est.add(10, 5, 0)
    assert not est.add(0, 1000, 0)
    assert est.samples_total == 0
