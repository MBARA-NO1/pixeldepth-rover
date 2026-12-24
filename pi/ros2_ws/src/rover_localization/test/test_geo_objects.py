"""geo_mapper's obstacles and markers: transform, clustering, files."""
import csv
import json
import math
import os

import pytest

from rover_localization.core import rotate
from rover_localization.geo import EnuFrame
from rover_localization.geo_objects import (ObjectRecorder, ObstacleMap, observation_sigma,
                                            phone_to_enu)

FRAME = EnuFrame(35.5166008, 134.1717764, 51.3)


def localizer_tf(theta_deg, t_e, t_n, t_u=0.0):
    """What localizer_node publishes for a solution: rotation yaw = 90 deg - theta."""
    return (t_e, t_n, t_u, math.radians(90.0 - theta_deg))


@pytest.mark.parametrize('theta', [0.0, 37.0, 90.0, 200.0, -75.0])
def test_transform_matches_the_localizer(theta):
    """phone_map (x forward, y left) through the tf == core.rotate on (right, forward)."""
    x, y = 2.5, 1.0                       # 2.5 m forward, 1 m left
    e, n, u = phone_to_enu(x, y, 0.3, localizer_tf(theta, 10.0, -4.0, 1.0))
    de, dn = rotate(theta, -y, x)
    assert e == pytest.approx(10.0 + de) and n == pytest.approx(-4.0 + dn)
    assert u == pytest.approx(1.3)


def test_dummy_phone_obstacle_with_forward_east():
    """dummy_phone: heading_offset 90 (phone forward = east); obstacle at x=-1 (left), fwd=2.5."""
    e, n, _ = phone_to_enu(2.5, 1.0, 0.0, localizer_tf(90.0, 0.0, 0.0))
    assert (e, n) == (pytest.approx(2.5), pytest.approx(1.0))


def test_sigma_grows_with_range():
    near = observation_sigma(0.02, 5.0, 1.0)
    far = observation_sigma(0.02, 5.0, 5.0)
    assert far > near
    assert far == pytest.approx(math.sqrt(0.02 ** 2 + (5 * math.radians(5)) ** 2 + 0.05 ** 2))


def snap(*pts, sigma=0.1):
    return [(e, n, 0.0, sigma, 0.2, 0.3, 0.1) for e, n in pts]


def test_clustering_and_confirmation():
    m = ObstacleMap(radius_m=0.5, min_obs=3)
    m.add_snapshot(0.0, snap((0.0, 0.0), (3.0, 0.0)), 0)
    m.add_snapshot(0.5, snap((0.1, 0.05), (3.1, -0.1)), 0)
    assert len(m.clusters) == 2 and m.confirmed() == []
    m.add_snapshot(1.0, snap((-0.05, 0.0)), 0)
    (c,) = m.confirmed()
    assert c.count == 3 and c.mean.pos[0] == pytest.approx(0.05 / 3, abs=1e-9)
    m.add_snapshot(1.5, snap((1.5, 0.0)), 0)              # 1.5 m away: a new one
    assert len(m.clusters) == 3


def test_one_cluster_takes_one_obstacle_per_snapshot():
    m = ObstacleMap(radius_m=0.5, min_obs=1)
    m.add_snapshot(0.0, snap((0.0, 0.0)), 0)
    ids = m.add_snapshot(0.5, snap((0.3, 0.0), (0.1, 0.0)), 0)   # both within 0.5 m
    assert ids[1] == 1 and ids[0] == 2                    # nearest joins, the other is new
    assert m.clusters[0].count == 2


def test_weighted_mean_prefers_accurate_observations():
    m = ObstacleMap(radius_m=1.0, min_obs=1)
    m.add_snapshot(0.0, snap((0.0, 0.0), sigma=0.05), 0)
    m.add_snapshot(0.5, snap((0.6, 0.0), sigma=0.5), 0)
    assert m.clusters[0].mean.pos[0] == pytest.approx(0.6 / 101, rel=1e-6)


def test_recorder_files(tmp_path):
    rec = ObjectRecorder(str(tmp_path), FRAME.to_lla, radius_m=0.5, min_obs=3)
    q = (5.0, 0.02)
    for k in range(3):
        rec.add_obstacles(100.0 + k, 0, [(2.5, 1.0, 0.0, 2.7, 0.4, 0.3, 0.15),
                                         (8.0, 8.0, 0.0, 3.0, 0.2, 0.2, 0.1)][:1 if k else 2], q)
        rec.add_markers(100.0 + k, 0, [(17, 3.1, 0.5, 0.02, 3.1, 10 + k, 0.03)], q)
    rec.reject('heading_uncertain')
    rec.close()
    obs = json.load(open(os.path.join(tmp_path, 'obstacles.geojson')))
    (feat,) = obs['features']                             # the one seen 3 times
    lat, lon, _ = FRAME.to_lla(2.5, 1.0, 0.0)
    assert feat['geometry']['coordinates'][:2] == [pytest.approx(lon, abs=1e-9),
                                                   pytest.approx(lat, abs=1e-9)]
    assert feat['properties']['observations'] == 3
    mk = json.load(open(os.path.join(tmp_path, 'markers.geojson')))
    (m,) = mk['features']
    assert m['properties']['id'] == 17 and m['properties']['phone_observations'] == 12
    with open(os.path.join(tmp_path, 'observations.csv'), newline='') as f:
        rows = list(csv.DictReader(f))
    assert [r['kind'] for r in rows].count('obstacle') == 4
    assert [r['kind'] for r in rows].count('marker') == 3
    s = rec.summary()
    assert s['obstacles_confirmed'] == 1 and s['obstacle_clusters'] == 2
    assert s['markers'] == [17] and s['rejected_snapshots'] == {'heading_uncertain': 1}
