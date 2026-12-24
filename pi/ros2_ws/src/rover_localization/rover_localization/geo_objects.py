"""Phone obstacles and ArUco markers on the geo map (PHONE_PI_INTERFACE.md 6.3, 7). No ROS.

Observations arrive in phone_map (REP-103: x forward, y left) and are turned into ENU with the
localizer's transform (tf enu -> phone_map: translation t, rotation yaw about z):
    e = t_e + cos(yaw) x - sin(yaw) y,   n = t_n + sin(yaw) x + cos(yaw) y,   u = t_u + z
Obstacles carry no ID (the phone renumbers them every snapshot), so they are clustered by
position: an observation within radius_m of a cluster joins it, and a cluster with min_obs
snapshots is confirmed. Markers are kept per ArUco id. Positions are weighted means with weight
1/sigma^2, sigma being the position uncertainty of that observation (transform + range * heading).
"""
import csv
import datetime
import json
import math
import os

OBS_FIELDS = ('time_iso', 't_unix', 'kind', 'id', 'cluster', 'lat_deg', 'lon_deg', 'e_m', 'n_m',
              'u_m', 'sigma_m', 'range_m', 'width_m', 'length_m', 'height_m', 'map_epoch',
              'theta_sigma_deg', 'position_sigma_m')


def phone_to_enu(x, y, z, tf):
    """tf = (t_e, t_n, t_u, yaw_rad) of enu -> phone_map."""
    t_e, t_n, t_u, yaw = tf
    c, s = math.cos(yaw), math.sin(yaw)
    return t_e + c * x - s * y, t_n + s * x + c * y, t_u + z


def observation_sigma(position_sigma_m, theta_sigma_deg, range_m, floor_m=0.05):
    """Position uncertainty of an observed point: the camera's position plus the heading error
    times the distance from the camera (and a floor for the phone's own error)."""
    lateral = range_m * math.radians(theta_sigma_deg)
    return math.sqrt(position_sigma_m ** 2 + lateral ** 2 + floor_m ** 2)


class _Mean:
    """Weighted mean of 2-D/3-D positions with weight 1/sigma^2."""

    def __init__(self):
        self.w = self.e = self.n = self.u = 0.0

    def add(self, e, n, u, sigma):
        w = 1.0 / max(sigma, 1e-3) ** 2
        self.w += w
        self.e += w * e
        self.n += w * n
        self.u += w * u

    @property
    def pos(self):
        return self.e / self.w, self.n / self.w, self.u / self.w

    @property
    def sigma(self):
        return 1.0 / math.sqrt(self.w)


class ObstacleCluster:
    def __init__(self, cid, t):
        self.id = cid
        self.mean = _Mean()
        self.count = 0               # snapshots that saw it
        self.first_t = self.last_t = t
        self.width = self.length = self.height = 0.0
        self.epochs = set()

    def add(self, t, e, n, u, sigma, width, length, height, epoch):
        self.mean.add(e, n, u, sigma)
        self.count += 1
        self.last_t = t
        k = self.count
        self.width += (width - self.width) / k        # running means of the reported size
        self.length += (length - self.length) / k
        self.height += (height - self.height) / k
        self.epochs.add(epoch)


class ObstacleMap:
    def __init__(self, radius_m=0.5, min_obs=3):
        self.radius_m = radius_m
        self.min_obs = min_obs
        self.clusters = []

    def confirmed(self):
        return [c for c in self.clusters if c.count >= self.min_obs]

    def add_snapshot(self, t, items, epoch):
        """items: [(e, n, u, sigma, width, length, height)] of one phone snapshot.
        Each cluster takes at most one obstacle of a snapshot (nearest first).
        Returns the cluster id of every item."""
        pairs = []
        for i, it in enumerate(items):
            for c in self.clusters:
                ce, cn, _ = c.mean.pos
                d = math.hypot(it[0] - ce, it[1] - cn)
                if d <= self.radius_m:
                    pairs.append((d, i, c))
        pairs.sort(key=lambda p: p[0])
        taken, ids = set(), [None] * len(items)
        for _, i, c in pairs:
            if ids[i] is None and c.id not in taken:
                ids[i] = c.id
                taken.add(c.id)
                c.add(t, *items[i], epoch)
        for i, it in enumerate(items):
            if ids[i] is None:
                c = ObstacleCluster(len(self.clusters) + 1, t)
                c.add(t, *it, epoch)
                self.clusters.append(c)
                ids[i] = c.id
        return ids


class MarkerEntry:
    def __init__(self, mid, t):
        self.id = mid
        self.mean = _Mean()
        self.count = 0
        self.first_t = self.last_t = t
        self.phone_observations = 0
        self.spread_m = math.nan
        self.epochs = set()


class MarkerMap:
    def __init__(self):
        self.markers = {}

    def add(self, t, mid, e, n, u, sigma, phone_observations, spread_m, epoch):
        m = self.markers.get(mid)
        if m is None:
            m = self.markers[mid] = MarkerEntry(mid, t)
        m.mean.add(e, n, u, sigma)
        m.count += 1
        m.last_t = t
        m.phone_observations = phone_observations
        m.spread_m = spread_m
        m.epochs.add(epoch)


def _iso(t):
    return datetime.datetime.fromtimestamp(t).isoformat(timespec='milliseconds')


def _write_atomic(path, text):
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        f.write(text)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


class ObjectRecorder:
    """Obstacles and markers of one recording, in the same folder as the track.

    observations.csv  every converted observation (appended as it comes)
    obstacles.geojson confirmed obstacle clusters (Points)
    markers.geojson   ArUco markers (Points)
    Positions are given in the localizer's ENU (datum); to_lla converts them to lat/lon.
    """

    def __init__(self, directory, to_lla, radius_m=0.5, min_obs=3):
        self.dir = directory
        self.to_lla = to_lla
        self.obstacles = ObstacleMap(radius_m, min_obs)
        self.markers = MarkerMap()
        self.rejected = {}            # reason -> count of snapshots not used
        f = open(os.path.join(directory, 'observations.csv'), 'w', newline='', encoding='utf-8')
        self._csv = (f, csv.writer(f))
        self._csv[1].writerow(OBS_FIELDS)
        f.flush()

    def reject(self, reason):
        self.rejected[reason] = self.rejected.get(reason, 0) + 1

    def _row(self, t, kind, oid, cluster, e, n, u, sigma, rng, w, ln, h, epoch, q):
        lat, lon, _ = self.to_lla(e, n, u)
        self._csv[1].writerow((_iso(t), f'{t:.3f}', kind, oid, cluster, f'{lat:.9f}',
                               f'{lon:.9f}', f'{e:.3f}', f'{n:.3f}', f'{u:.3f}', f'{sigma:.3f}',
                               f'{rng:.2f}', f'{w:.2f}', f'{ln:.2f}', f'{h:.2f}', epoch,
                               f'{q[0]:.1f}', f'{q[1]:.3f}'))

    def add_obstacles(self, t, epoch, items, quality):
        """items: [(e, n, u, range_m, width, length, height)]; quality: (theta_sigma_deg,
        position_sigma_m) of the transform used."""
        obs = [(e, n, u, observation_sigma(quality[1], quality[0], rng), w, ln, h)
               for e, n, u, rng, w, ln, h in items]
        ids = self.obstacles.add_snapshot(t, obs, epoch)
        for (e, n, u, sigma, w, ln, h), cid, it in zip(obs, ids, items):
            self._row(t, 'obstacle', '', cid, e, n, u, sigma, it[3], w, ln, h, epoch, quality)
        self._csv[0].flush()
        return ids

    def add_markers(self, t, epoch, items, quality):
        """items: [(id, e, n, u, range_m, phone_observations, spread_m)]."""
        for mid, e, n, u, rng, nobs, spread in items:
            sigma = math.hypot(observation_sigma(quality[1], quality[0], rng), spread)
            self.markers.add(t, mid, e, n, u, sigma, nobs, spread, epoch)
            self._row(t, 'marker', mid, '', e, n, u, sigma, rng, 0.0, 0.0, 0.0, epoch, quality)
        self._csv[0].flush()

    # --- output ---
    def _point(self, e, n, u, props):
        lat, lon, h = self.to_lla(e, n, u)
        return {'type': 'Feature', 'properties': props, 'geometry': {
            'type': 'Point', 'coordinates': [round(lon, 9), round(lat, 9), round(h, 3)]}}

    def obstacles_geojson(self):
        feats = []
        for c in self.obstacles.confirmed():
            e, n, u = c.mean.pos
            feats.append(self._point(e, n, u, {
                'id': c.id, 'observations': c.count, 'sigma_m': round(c.mean.sigma, 3),
                'width_m': round(c.width, 2), 'length_m': round(c.length, 2),
                'height_m': round(c.height, 2), 'first_seen': _iso(c.first_t),
                'last_seen': _iso(c.last_t), 'map_epochs': sorted(c.epochs)}))
        return {'type': 'FeatureCollection', 'features': feats}

    def markers_geojson(self):
        feats = []
        for m in sorted(self.markers.markers.values(), key=lambda m: m.id):
            e, n, u = m.mean.pos
            feats.append(self._point(e, n, u, {
                'id': m.id, 'snapshots': m.count, 'sigma_m': round(m.mean.sigma, 3),
                'phone_observations': m.phone_observations,
                'spread_m': None if not math.isfinite(m.spread_m) else round(m.spread_m, 3),
                'first_seen': _iso(m.first_t), 'last_seen': _iso(m.last_t),
                'map_epochs': sorted(m.epochs)}))
        return {'type': 'FeatureCollection', 'features': feats}

    def summary(self):
        return {'obstacles_confirmed': len(self.obstacles.confirmed()),
                'obstacle_clusters': len(self.obstacles.clusters),
                'markers': sorted(self.markers.markers),
                'rejected_snapshots': dict(self.rejected),
                'settings': {'obstacle_radius_m': self.obstacles.radius_m,
                             'obstacle_min_observations': self.obstacles.min_obs}}

    def save(self):
        self._csv[0].flush()
        os.fsync(self._csv[0].fileno())
        _write_atomic(os.path.join(self.dir, 'obstacles.geojson'),
                      json.dumps(self.obstacles_geojson(), ensure_ascii=False))
        _write_atomic(os.path.join(self.dir, 'markers.geojson'),
                      json.dumps(self.markers_geojson(), ensure_ascii=False))

    def close(self):
        self.save()
        self._csv[0].close()
