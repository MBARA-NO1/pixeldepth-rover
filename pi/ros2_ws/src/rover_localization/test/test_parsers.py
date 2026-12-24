import json
import math
import struct

import pytest

from rover_localization import ubx, witmotion
from rover_localization.geo import EnuFrame


def nav_pvt_payload(lat=35.5166371, lon=134.1716382, h=32.18, fix=3, flags=0x81, sv=12,
                    hacc=0.014):
    p = bytearray(92)
    struct.pack_into('<I', p, 0, 123456)
    p[20], p[21], p[23] = fix, flags, sv
    struct.pack_into('<iiiiII', p, 24, round(lon * 1e7), round(lat * 1e7), round(h * 1000),
                     round((h - 30) * 1000), round(hacc * 1000), 30)
    struct.pack_into('<ii', p, 60, 500, round(91.5e5))
    return bytes(p)


def test_ubx_reader_and_nav_pvt():
    data = b'$GNGGA,junk\r\n' + ubx.frame(1, 7, nav_pvt_payload())
    rd = ubx.UbxReader()
    frames = rd.feed(data[:20]) + rd.feed(data[20:])
    assert [(c, i) for c, i, _ in frames] == [(1, 7)]
    pvt = ubx.parse_nav_pvt(frames[0][2])
    assert pvt.rtk == 'fixed' and pvt.num_sv == 12
    assert pvt.lat_deg == pytest.approx(35.5166371) and pvt.h_acc_m == pytest.approx(0.014)
    assert pvt.heading_motion_deg == pytest.approx(91.5)
    # bad checksum is dropped
    bad = bytearray(ubx.frame(1, 7, nav_pvt_payload()))
    bad[-1] ^= 0xFF
    assert ubx.UbxReader().feed(bytes(bad)) == []


@pytest.mark.parametrize('flags,fix,rtk', [(0x01, 3, 'single'), (0x41, 3, 'float'),
                                           (0x81, 3, 'fixed'), (0x00, 0, 'none')])
def test_rtk_state(flags, fix, rtk):
    assert ubx.parse_nav_pvt(nav_pvt_payload(fix=fix, flags=flags)).rtk == rtk


def wit_packet(kind, a, b, c):
    p = bytes((0x55, kind)) + struct.pack('<hhhh', a, b, c, 0)
    return p + bytes((sum(p) & 0xFF,))


def test_wit_reader():
    data = b'\x00\x55' + wit_packet(0x53, 16384, 0, 0) + wit_packet(0x54, 100, 200, -300)
    out = witmotion.WitReader().feed(data)
    assert out == [(0x53, (16384, 0, 0)), (0x54, (100, 200, -300))]
    assert witmotion.angles_deg((16384, 0, 0))[0] == pytest.approx(90.0)


def test_heading_level_and_tilted():
    dip = 45.0
    # X axis pointing east (heading 90): the north field component lies along +Y (left)
    m = (0.0, math.cos(math.radians(dip)), -math.sin(math.radians(dip)))
    hdg, norm, d = witmotion.heading(m, 0.0, 0.0)
    assert hdg == pytest.approx(90.0) and d == pytest.approx(dip) and norm == pytest.approx(1.0)
    # tilt the sensor: the reading in the sensor frame is the inverse rotation of the level one
    roll, pitch = 12.0, -8.0
    r, p = math.radians(roll), math.radians(pitch)
    x, y, z = m
    x, z = x * math.cos(p) - z * math.sin(p), x * math.sin(p) + z * math.cos(p)    # Ry(-p)
    y, z = y * math.cos(r) + z * math.sin(r), -y * math.sin(r) + z * math.cos(r)   # Rx(-r)
    hdg2, _n, d2 = witmotion.heading((x, y, z), roll, pitch)
    assert hdg2 == pytest.approx(90.0, abs=1e-6) and d2 == pytest.approx(dip)


def test_calibration(tmp_path):
    f = tmp_path / 'c.json'
    f.write_text(json.dumps({'offset': [1, 2, 3], 'matrix': [[2, 0, 0], [0, 1, 0], [0, 0, 1]],
                             'radius_mean': 50}))
    cal = witmotion.MagCalibration.load(str(f))
    assert cal.apply((11, 2, 3)) == [20.0, 0.0, 0.0] and cal.radius == 50


def test_enu_round_trip():
    fr = EnuFrame(35.5166, 134.1718, 40.0)
    assert fr.to_enu(35.5166, 134.1718, 40.0) == pytest.approx((0, 0, 0), abs=1e-6)
    e, n, u = fr.to_enu(35.5166 + 1e-5, 134.1718 + 1e-5, 41.0)
    assert n == pytest.approx(1.109, abs=0.01) and e == pytest.approx(0.907, abs=0.01)
    assert u == pytest.approx(1.0, abs=0.01)
    lat, lon, h = fr.to_lla(e, n, u)
    assert (lat, lon, h) == pytest.approx((35.5166 + 1e-5, 134.1718 + 1e-5, 41.0), abs=1e-9)


def test_epoch_clock_removes_jitter_over_week_rollover():
    import random
    rng = random.Random(3)
    clock, start = ubx.EpochClock(0.08), 1798329540.0     # any Pi time
    for k in range(120):
        true = start + k
        itow = round(((604740 + k) % 604800) * 1000)
        delay = 0.08 if k == 3 else rng.uniform(0.08, 0.28)
        s = clock.stamp(itow, true + delay)
        if k > 3:
            assert s == pytest.approx(true, abs=1e-3)
