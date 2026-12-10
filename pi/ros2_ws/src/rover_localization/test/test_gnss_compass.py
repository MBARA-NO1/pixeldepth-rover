"""GNSS + compass only: bias learning from straight RTK driving, fallbacks."""
import math
import random

import pytest

from rover_localization.gnss_compass import GcParams, GnssCompassFuser
from rover_localization.core import wrap180


def drive(fz, heading, seconds, t0=0.0, start=(0.0, 0.0), speed=0.5, bias=7.0, hacc=0.02,
          compass=True, disturbed=False, rng=None, turn_rate=0.0):
    """Compass 10 Hz (true + bias + noise), GNSS 1 Hz along the path. Returns the end position."""
    rng = rng or random.Random(3)
    e, n = start
    h = heading
    for k in range(int(seconds * 10)):
        t = t0 + k / 10.0
        h = (h + turn_rate / 10.0) % 360
        e += speed / 10.0 * math.sin(math.radians(h))
        n += speed / 10.0 * math.cos(math.radians(h))
        if compass:
            fz.add_compass(t, h + bias + rng.gauss(0, 1.0), disturbed)
        if k % 10 == 0:
            fz.add_gnss(t, e + rng.gauss(0, 0.01), n + rng.gauss(0, 0.01), 30.0, hacc)
    return (e, n), h, t0 + seconds


def test_compass_only_when_standing():
    fz = GnssCompassFuser()
    assert fz.state(0).state == 'waiting_gnss'
    drive(fz, 120.0, 5, speed=0.0)
    s = fz.state(5.0)
    assert s.state == 'ok' and s.heading_source == 'compass'
    assert s.heading == pytest.approx(127.0, abs=1.5)      # bias not known yet
    assert s.bias_samples == 0


def test_bias_learned_driving_straight():
    fz = GnssCompassFuser()
    drive(fz, 120.0, 40)
    s = fz.state(40.0)
    assert s.heading_source == 'compass-bias'
    assert s.bias_samples >= 5
    assert s.compass_bias == pytest.approx(7.0, abs=1.0)
    assert s.heading == pytest.approx(120.0, abs=1.5)
    assert s.track_heading == pytest.approx(120.0, abs=2.0)


def test_turning_and_float_do_not_learn():
    fz = GnssCompassFuser()
    drive(fz, 0.0, 40, turn_rate=20.0)            # constant turning
    assert fz.state(40.0).bias_samples == 0
    fz2 = GnssCompassFuser()
    drive(fz2, 0.0, 40, hacc=0.5)                  # RTK float
    assert fz2.state(40.0).bias_samples == 0


def test_reversing_ignored():
    fz = GnssCompassFuser()
    drive(fz, 90.0, 30, speed=-0.5)               # driving backwards: track is 180 deg off
    assert fz.state(30.0).bias_samples == 0


def test_disturbed_compass_falls_back_to_track_then_hold():
    fz = GnssCompassFuser()
    pos, h, t = drive(fz, 45.0, 20)
    pos, h, t = drive(fz, 45.0, 10, t0=t, start=pos, disturbed=True)
    s = fz.state(t)
    assert s.heading_source == 'track' and s.compass_disturbed
    assert s.heading == pytest.approx(45.0, abs=2.0)
    s = fz.state(t + 10)                           # no fresh data at all
    assert s.heading_source == 'hold' and s.heading_sigma > 5
    assert s.state == 'gnss_stale'


def test_antenna_offset():
    fz = GnssCompassFuser(GcParams(antenna_offset=(0.5, 0.0, 0.3)))
    fz.add_compass(0.0, 90.0)
    fz.add_gnss(0.0, 10.0, 0.0, 1.0, 0.02)
    s = fz.state(0.0)
    assert (s.e, s.n, s.u) == pytest.approx((9.5, 0.0, 0.7))
