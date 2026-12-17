"""GNSS track map: records RTK positions to CSV / GeoJSON. No ROS (used by geo_mapper).

Output directory per recording: <output_dir>/<YYYYmmdd_HHMMSS>/
  track.csv      one row per recorded point, appended and flushed as it comes
  track.geojson  LineStrings, split where the RTK state changes or the track has a gap
  info.json      summary (time, length, point counts per RTK state, map origin)
Coordinates: WGS84 lat/lon, height above the ellipsoid; e/n/u in metres from the first point.
"""
import csv
import datetime
import json
import math
import os
import time

from .geo import EnuFrame

CSV_FIELDS = ('time_iso', 't_unix', 'lat_deg', 'lon_deg', 'height_m', 'h_msl_m', 'e_m', 'n_m',
              'u_m', 'rtk', 'fix_type', 'num_sv', 'h_acc_m', 'v_acc_m', 'speed_mps',
              'course_deg', 'rtcm_age_s', 'new_segment')
QUALITIES = ('fixed', 'float', 'other')


def quality(rtk):
    """RTK state -> line class: fixed / float / other (single, none, ...)."""
    return rtk if rtk in ('fixed', 'float') else 'other'


def _num(v, nd):
    return '' if v is None or not math.isfinite(v) else f'{v:.{nd}f}'


def _write_atomic(path, text):
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        f.write(text)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


class TrackRecorder:
    def __init__(self, output_dir='~/maps', min_step_m=0.05, max_hacc_m=1.0, gap_s=3.0):
        self.output_dir = os.path.expanduser(output_dir)
        self.min_step_m = min_step_m
        self.max_hacc_m = max_hacc_m
        self.gap_s = gap_s
        self.dir = None
        self.recording = False
        self._csv = None
        self.extra_info = None   # callable -> dict merged into summary() (obstacles, markers)
        self._reset()

    def _reset(self):
        self.points = []         # (t_unix, lat, lon, h, e, n, u, quality, new_segment)
        self._last_valid_t = None  # last accepted solution, recorded or thinned out
        self.frame = None
        self.length_m = 0.0
        self.counts = {q: 0 for q in QUALITIES}
        self.skipped = 0         # samples dropped for h_acc > max_hacc_m (or no position)
        self.started = self.stopped = None

    def ensure_frame(self, lat, lon, h):
        """Map origin from something other than a track point (objects seen before any)."""
        if self.frame is None:
            self.frame = EnuFrame(lat, lon, h)
        return self.frame

    # --- recording ---
    def start(self, t_unix):
        if self.recording:
            self.stop(t_unix)
        self._reset()
        name = datetime.datetime.fromtimestamp(t_unix).strftime('%Y%m%d_%H%M%S')
        path = os.path.join(self.output_dir, name)
        k = 1
        while os.path.exists(path):
            k += 1
            path = os.path.join(self.output_dir, f'{name}_{k}')
        os.makedirs(path)
        self.dir = path
        self.started = t_unix
        f = open(os.path.join(path, 'track.csv'), 'w', newline='', encoding='utf-8')
        self._csv = (f, csv.writer(f))
        self._csv[1].writerow(CSV_FIELDS)
        f.flush()
        self.recording = True
        self.save()
        return path

    def add(self, t_unix, lat, lon, h, rtk, h_acc, fix_type=0, num_sv=0, h_msl=math.nan,
            v_acc=math.nan, speed=math.nan, course=math.nan, rtcm_age=math.nan):
        """One GNSS solution. Returns True if it was recorded."""
        if not self.recording:
            return False
        if not (math.isfinite(lat) and math.isfinite(lon) and math.isfinite(h_acc)) \
                or fix_type < 2 or h_acc > self.max_hacc_m:
            self.skipped += 1
            return False
        if not math.isfinite(h):
            h = 0.0
        if self.frame is None:
            self.frame = EnuFrame(lat, lon, h)
        e, n, u = self.frame.to_enu(lat, lon, h)
        q = quality(rtk)
        # A gap is a time without usable solutions, not a pause thinned out while standing still.
        gap = self._last_valid_t is not None and t_unix - self._last_valid_t > self.gap_s
        self._last_valid_t = t_unix
        if self.points:
            p = self.points[-1]
            step = math.hypot(e - p[4], n - p[5])
            if step < self.min_step_m and q == p[7] and not gap:
                return False                    # standing still: keep the file small
            if not gap:
                self.length_m += step
        new_seg = not self.points or gap
        self.points.append((t_unix, lat, lon, h, e, n, u, q, new_seg))
        self.counts[q] += 1
        iso = datetime.datetime.fromtimestamp(t_unix).isoformat(timespec='milliseconds')
        self._csv[1].writerow((iso, f'{t_unix:.3f}', f'{lat:.9f}', f'{lon:.9f}', f'{h:.3f}',
                               _num(h_msl, 3), f'{e:.3f}', f'{n:.3f}', f'{u:.3f}', rtk, fix_type,
                               num_sv, _num(h_acc, 3), _num(v_acc, 3), _num(speed, 3),
                               _num(course, 1), _num(rtcm_age, 1), int(new_seg)))
        self._csv[0].flush()
        return True

    def stop(self, t_unix):
        if not self.recording:
            return None
        self.recording = False
        self.stopped = t_unix
        self.save()
        self._csv[0].close()
        self._csv = None
        return self.dir

    # --- output ---
    def segments(self):
        """[(quality, [points])]: a new line where the RTK class changes (sharing the point,
        so the drawn track stays connected) or after a gap of more than gap_s without usable
        solutions (standing still is not a gap: those samples are only thinned out)."""
        segs = []
        for p in self.points:
            if segs:
                q, pts = segs[-1]
                if p[8]:
                    segs.append((p[7], [p]))
                    continue
                if p[7] != q:
                    segs.append((p[7], [pts[-1], p]))
                    continue
                pts.append(p)
            else:
                segs.append((p[7], [p]))
        return segs

    def geojson(self):
        feats = []
        for q, pts in self.segments():
            coords = [[round(p[2], 9), round(p[1], 9), round(p[3], 3)] for p in pts]
            geom = ({'type': 'LineString', 'coordinates': coords} if len(coords) > 1
                    else {'type': 'Point', 'coordinates': coords[0]})
            feats.append({'type': 'Feature', 'geometry': geom, 'properties': {
                'rtk': q, 'points': len(pts),
                'start': datetime.datetime.fromtimestamp(pts[0][0]).isoformat(timespec='seconds'),
                'end': datetime.datetime.fromtimestamp(pts[-1][0]).isoformat(timespec='seconds'),
                'stroke': {'fixed': '#1a7f4b', 'float': '#e0a030', 'other': '#c0392b'}[q]}})
        return {'type': 'FeatureCollection', 'features': feats}

    def summary(self):
        n = len(self.points)
        if self.stopped is not None:
            end = self.stopped
        elif self.recording:
            end = max(time.time(), self.points[-1][0] if self.points else 0.0)
        else:
            end = self.points[-1][0] if self.points else self.started
        out = {
            'recording': self.recording, 'dir': self.dir,
            'start': None if self.started is None else
            datetime.datetime.fromtimestamp(self.started).isoformat(timespec='seconds'),
            'duration_s': None if self.started is None else round(end - self.started, 1),
            'points': n, 'length_m': round(self.length_m, 2),
            'counts': dict(self.counts), 'skipped': self.skipped,
            'fixed_ratio': round(self.counts['fixed'] / n, 3) if n else None,
            'origin': None if self.frame is None else
            {'lat_deg': self.frame.lat_deg, 'lon_deg': self.frame.lon_deg,
             'height_m': self.frame.h_m},
            'settings': {'min_step_m': self.min_step_m, 'max_hacc_m': self.max_hacc_m,
                         'gap_s': self.gap_s},
        }
        if self.extra_info is not None:
            out.update(self.extra_info())
        return out

    def save(self):
        """Rewrite GeoJSON and info.json, and push the CSV to the disk (SD card)."""
        if self.dir is None:
            return
        if self._csv is not None:
            self._csv[0].flush()
            os.fsync(self._csv[0].fileno())
        _write_atomic(os.path.join(self.dir, 'track.geojson'),
                      json.dumps(self.geojson(), ensure_ascii=False))
        _write_atomic(os.path.join(self.dir, 'info.json'),
                      json.dumps(self.summary(), ensure_ascii=False, indent=1))
