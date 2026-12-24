"""geo_mapper's track recorder: thinning, filtering, segments and the files it writes."""
import csv
import json
import math
import os

import pytest

from rover_localization.geo import EnuFrame
from rover_localization.track_map import TrackRecorder

ORIGIN = (35.5166008, 134.1717764, 51.3)
FRAME = EnuFrame(*ORIGIN)


def add(rec, t, e, n, rtk='fixed', hacc=0.02, fix_type=3):
    lat, lon, h = FRAME.to_lla(e, n, 0.0)
    return rec.add(t, lat, lon, h, rtk, hacc, fix_type=fix_type, num_sv=20)


@pytest.fixture
def rec(tmp_path):
    r = TrackRecorder(output_dir=str(tmp_path), min_step_m=0.05, max_hacc_m=1.0, gap_s=3.0)
    r.start(1_800_000_000.0)
    yield r
    if r.recording:
        r.stop(1_800_000_999.0)


def test_not_recording_ignores_samples(tmp_path):
    r = TrackRecorder(output_dir=str(tmp_path))
    assert not add(r, 0.0, 0.0, 0.0)
    assert r.points == []


def test_straight_line_length_and_csv(rec):
    t0 = 1_800_000_000.0
    for k in range(11):                          # 10 m east, 1 m/s, 1 Hz
        assert add(rec, t0 + k, float(k), 0.0)
    assert rec.length_m == pytest.approx(10.0, abs=0.01)
    rec.stop(t0 + 11)
    with open(os.path.join(rec.dir, 'track.csv'), newline='') as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 11
    assert float(rows[0]['e_m']) == pytest.approx(0.0, abs=1e-3)
    assert float(rows[-1]['e_m']) == pytest.approx(10.0, abs=1e-3)
    assert rows[-1]['rtk'] == 'fixed'


def test_standing_still_is_thinned_but_rtk_change_is_kept(rec):
    t0 = 1_800_000_000.0
    assert add(rec, t0, 0.0, 0.0, rtk='float')
    assert not add(rec, t0 + 1, 0.01, 0.0, rtk='float')    # 1 cm: noise
    assert add(rec, t0 + 2, 0.01, 0.0, rtk='fixed')        # FIX now: new segment starts here
    assert not add(rec, t0 + 3, 0.02, 0.01, rtk='fixed')
    assert len(rec.points) == 2


def test_inaccurate_and_no_fix_are_skipped(rec):
    t0 = 1_800_000_000.0
    assert not add(rec, t0, 0.0, 0.0, rtk='single', hacc=2.5)
    assert not add(rec, t0 + 1, 0.0, 0.0, fix_type=0)
    assert not rec.add(t0 + 2, math.nan, math.nan, 0.0, 'none', 0.1, fix_type=3)
    assert rec.skipped == 3 and rec.points == []
    assert add(rec, t0 + 3, 0.0, 0.0, rtk='single', hacc=0.8)
    assert rec.counts == {'fixed': 0, 'float': 0, 'other': 1}


def test_segments_split_on_rtk_change_and_gap(rec):
    t0 = 1_800_000_000.0
    for k in range(3):
        add(rec, t0 + k, float(k), 0.0, rtk='fixed')
    for k in range(3, 5):
        add(rec, t0 + k, float(k), 0.0, rtk='float')
    add(rec, t0 + 20, 10.0, 0.0, rtk='float')                 # after a 15 s gap
    add(rec, t0 + 21, 11.0, 0.0, rtk='float')
    segs = rec.segments()
    assert [(q, len(p)) for q, p in segs] == [('fixed', 3), ('float', 3), ('float', 2)]
    assert segs[1][1][0] is segs[0][1][-1]                    # connected at the change
    assert rec.length_m == pytest.approx(5.0, abs=0.01)       # the gap is not counted


def test_standing_still_is_not_a_gap(rec):
    t0 = 1_800_000_000.0
    add(rec, t0, 0.0, 0.0)
    for k in range(1, 20):                                    # 19 s standing: thinned out
        assert not add(rec, t0 + k, 0.01, 0.0)
    assert add(rec, t0 + 20, 1.0, 0.0)                        # drives off
    assert [len(p) for _, p in rec.segments()] == [2]
    assert rec.length_m == pytest.approx(1.0, abs=0.01)


def test_gap_starts_a_new_segment_even_without_moving(rec):
    t0 = 1_800_000_000.0
    add(rec, t0, 0.0, 0.0)
    assert add(rec, t0 + 10, 0.01, 0.0)                       # 10 s without any solution
    assert [len(p) for _, p in rec.segments()] == [1, 1]


def test_files_written(rec):
    t0 = 1_800_000_000.0
    for k in range(5):
        add(rec, t0 + k, 0.0, float(k))
    d = rec.stop(t0 + 5)
    gj = json.load(open(os.path.join(d, 'track.geojson')))
    assert gj['type'] == 'FeatureCollection'
    (feat,) = gj['features']
    assert feat['geometry']['type'] == 'LineString'
    lon, lat, _ = feat['geometry']['coordinates'][0]
    assert lat == pytest.approx(ORIGIN[0], abs=1e-8) and lon == pytest.approx(ORIGIN[1], abs=1e-8)
    assert feat['properties']['rtk'] == 'fixed'
    info = json.load(open(os.path.join(d, 'info.json')))
    assert info['points'] == 5 and info['recording'] is False
    assert info['length_m'] == pytest.approx(4.0, abs=0.01) and info['fixed_ratio'] == 1.0
    assert not any(n.endswith('.tmp') for n in os.listdir(d))


def test_restart_makes_a_new_folder(rec):
    first = rec.dir
    add(rec, 1_800_000_000.0, 0.0, 0.0)
    second = rec.start(1_800_000_000.0)                       # same second: suffix _2
    assert second != first and second.endswith('_2')
    assert rec.points == [] and rec.recording
    assert json.load(open(os.path.join(first, 'info.json')))['points'] == 1
