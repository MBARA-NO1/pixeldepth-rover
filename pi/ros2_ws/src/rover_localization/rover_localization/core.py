"""phone_map -> ENU estimation (PHONE_PI_INTERFACE.md 6.3) from VIO, GNSS and compasses. No ROS.

Conventions
- phone_map points are (r, f, z) = (right, forward, up) in metres, as the phone sends them.
- Angles are degrees, clockwise seen from above (compass convention).
- theta = true heading of the phone_map forward axis. Then
    camera true heading = theta + vio_yaw
    e = r cos(theta) + f sin(theta) + t_e
    n = -r sin(theta) + f cos(theta) + t_n
    u = z + t_u

One Aligner holds one map_epoch: make a new one when the epoch changes.

Heading (theta) sources, combined by inverse variance:
- "trajectory": the RTK track of the camera (antenna + lever arm) fitted to the VIO track
  (2D rotation + translation). Needs RTK FIX (traj_max_hacc_m) and some travel (traj_min_span_m).
  Once found it is kept, with a slowly growing uncertainty, when the rover stops.
- "course": direction of travel from the GNSS velocity minus the direction of travel in the VIO.
  Works without RTK FIX, from the first metres; the phone may face any way relative to the travel.
- compasses ("witmotion", "phone_compass"): each observation gives theta = heading - vio_yaw;
  each source is a circular exponential average. When one of the above is available, a compass
  that disagrees by more than gate_sigma is left out.
Translation: the camera position is carried by the VIO and corrected by GNSS: at once with RTK FIX,
weakly and only after some travel without it (see Aligner._update_position).
"""
import math
from bisect import bisect_left
from collections import deque
from dataclasses import dataclass, field

import numpy as np


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def rotate(theta_deg, r, f):
    """phone_map (right, forward) -> (east, north) offsets. Works on floats and numpy arrays."""
    t = math.radians(theta_deg)
    c, s = math.cos(t), math.sin(t)
    return r * c + f * s, -r * s + f * c


def circular_mean(angles_deg, weights):
    a = np.radians(np.asarray(angles_deg, dtype=float))
    w = np.asarray(weights, dtype=float)
    return math.degrees(math.atan2(float(np.sum(w * np.sin(a))), float(np.sum(w * np.cos(a)))))


@dataclass
class Params:
    antenna_to_camera: tuple = (0.0, 0.0, 0.0)   # 6.4: forward, right, up (m) on the rover body
    camera_yaw_on_body_deg: float = 0.0           # camera viewing direction relative to rover forward
    vio_keep_s: float = 300.0
    vio_max_gap_s: float = 0.5        # do not interpolate the VIO track over longer gaps
    vio_max_extrap_s: float = 0.25
    gnss_pair_wait_s: float = 1.0     # wait this long for VIO to cover a GNSS sample's time
    compass_tau_s: float = 10.0
    compass_stale_s: float = 2.0
    traj_window_s: float = 120.0
    traj_max_hacc_m: float = 0.20
    traj_min_span_m: float = 2.0
    traj_min_pairs: int = 4
    course_min_speed_mps: float = 0.3
    course_speed_noise_mps: float = 0.1
    course_max_turn_deg: float = 20.0
    course_tau_s: float = 30.0
    course_min_count: int = 3
    traj_hold_drift_deg_per_min: float = 1.0
    gate_sigma: float = 3.0
    pos_max_hacc_m: float = 10.0
    # Without RTK FIX the position wanders by metres, slowly, and hAcc can claim 5 cm meanwhile
    unfixed_min_sigma_m: float = 1.5
    unfixed_step_m: float = 1.0       # VIO travel between two unfixed corrections
    unfixed_weight: float = 0.1       # their errors are correlated: weaker than sigma suggests
    pos_reset_m: float = 10.0         # further off than this (and 3 sigma) for pos_reset_n fixes:
    pos_reset_n: int = 30             # start again from GNSS
    gnss_timeout_s: float = 3.0       # older than this: state "vio_only"
    vio_drift_frac: float = 0.02      # position uncertainty added per metre travelled without GNSS
    vio_timeout_s: float = 3.0        # no VIO for this long: state "waiting_phone"


class VioTrack:
    """Time-ordered VIO camera samples (t, r, f, z, yaw) with interpolation."""

    def __init__(self, keep_s, max_gap_s):
        self.keep_s, self.max_gap_s = keep_s, max_gap_s
        self.t = deque()
        self.s = deque()

    def add(self, t, r, f, z, yaw):
        if self.t and t <= self.t[-1]:
            return False
        self.t.append(t)
        self.s.append((r, f, z, yaw))
        while self.t and self.t[0] < t - self.keep_s:
            self.t.popleft()
            self.s.popleft()
        return True

    @property
    def last_t(self):
        return self.t[-1] if self.t else None

    def latest(self):
        return (self.t[-1], *self.s[-1]) if self.t else None

    def at(self, t, max_extrap_s):
        """(r, f, z, yaw) at time t, or None."""
        if not self.t:
            return None
        if t >= self.t[-1]:
            return self.s[-1] if t - self.t[-1] <= max_extrap_s else None
        if t <= self.t[0]:
            return self.s[0] if self.t[0] - t <= max_extrap_s else None
        i = bisect_left(self.t, t)
        t0, t1 = self.t[i - 1], self.t[i]
        if t1 - t0 > self.max_gap_s:
            near = i - 1 if t - t0 < t1 - t else i
            return self.s[near] if abs(self.t[near] - t) <= max_extrap_s else None
        a = (t - t0) / (t1 - t0)
        s0, s1 = self.s[i - 1], self.s[i]
        return (s0[0] + a * (s1[0] - s0[0]), s0[1] + a * (s1[1] - s0[1]),
                s0[2] + a * (s1[2] - s0[2]), s0[3] + a * wrap180(s1[3] - s0[3]))


class HeadingFilter:
    """Circular exponential average of theta observations of one compass."""

    def __init__(self, tau_s, stale_s):
        self.tau_s, self.stale_s = tau_s, stale_s
        self._c = self._s = self._w = self._w_var = 0.0
        self._last_t = None

    def add(self, t, theta_deg, sigma_deg):
        if self._last_t is not None:
            k = math.exp(-max(0.0, t - self._last_t) / self.tau_s)
            self._c, self._s, self._w, self._w_var = (
                self._c * k, self._s * k, self._w * k, self._w_var * k)
        w = 1.0 / max(sigma_deg, 0.1) ** 2
        a = math.radians(theta_deg)
        self._c += w * math.cos(a)
        self._s += w * math.sin(a)
        self._w += w
        self._w_var += w * sigma_deg ** 2
        self._last_t = t if self._last_t is None else max(t, self._last_t)

    def value(self, now):
        """(theta, sigma) or None when there is no recent observation."""
        if self._last_t is None or now - self._last_t > self.stale_s or self._w <= 0:
            return None
        resultant = min(1.0, math.hypot(self._c, self._s) / self._w)
        spread = math.degrees(math.sqrt(max(0.0, -2.0 * math.log(max(resultant, 1e-9)))))
        sigma = max(math.sqrt(self._w_var / self._w), spread)
        return math.degrees(math.atan2(self._s, self._c)), sigma


@dataclass
class Pair:
    """A GNSS antenna position matched with the VIO camera pose at the same time."""
    t: float
    r: float
    f: float
    z: float
    yaw: float
    e: float
    n: float
    u: float
    hacc: float
    fixed: bool = True


@dataclass
class Solution:
    state: str = 'waiting_phone'   # waiting_phone / waiting_gnss / waiting_heading / ok / vio_only
    theta: float = math.nan
    theta_sigma: float = math.nan
    heading_source: str = ''
    theta_trajectory: float = math.nan
    theta_trajectory_sigma: float = math.nan
    theta_course: float = math.nan         # only while there is no trajectory
    theta_course_sigma: float = math.nan
    trajectory_span: float = math.nan
    theta_by_source: dict = field(default_factory=dict)
    t_e: float = math.nan
    t_n: float = math.nan
    t_u: float = math.nan
    position_sigma: float = math.nan
    gnss_age: float = math.nan

    @property
    def valid(self):
        return self.state in ('ok', 'vio_only')


class Aligner:
    def __init__(self, params=None):
        self.p = params or Params()
        self.vio = VioTrack(self.p.vio_keep_s, self.p.vio_max_gap_s)
        self.compasses = {}
        self.pairs = deque()
        self._pending = deque()
        self._pending_compass = deque(maxlen=1000)
        self._pending_course = deque(maxlen=50)
        self._course = HeadingFilter(self.p.course_tau_s, math.inf)
        self._course_n = 0
        self._course_t = None
        self._held_traj = None     # (t, theta, sigma) of the last trajectory fit
        self._new_pairs = deque(maxlen=30)   # not yet used for the position
        self._pos = None           # camera (e, n, u), VIO (r, f, z) there, sigma, t of the last GNSS
        self._unfixed_at = None    # VIO (r, f) of the last unfixed correction
        self._far = 0              # consecutive GNSS samples far from the estimate
        self.solution = Solution()

    # ---- inputs ------------------------------------------------------------------------------
    def add_vio(self, t, r, f, z, yaw):
        return self.vio.add(t, r, f, z, yaw)

    def add_compass(self, source, t, camera_heading_deg, sigma_deg, vio_yaw_deg=None):
        """A true heading of the camera viewing direction. vio_yaw_deg: the VIO yaw of the same
        frame if known (phone compass); otherwise the reading waits until the VIO track, which
        arrives later over Wi-Fi, covers t (see _pair_compass)."""
        if vio_yaw_deg is None or not math.isfinite(vio_yaw_deg):
            self._pending_compass.append((source, t, camera_heading_deg, sigma_deg))
            return True
        if source not in self.compasses:
            self.compasses[source] = HeadingFilter(self.p.compass_tau_s, self.p.compass_stale_s)
        self.compasses[source].add(t, wrap180(camera_heading_deg - vio_yaw_deg), sigma_deg)
        return True

    def add_gnss(self, t, e, n, u, hacc, fixed=True):
        """Antenna ENU position. Paired with VIO once the VIO track covers t (see process).
        fixed: RTK FIX, i.e. hacc can be trusted."""
        if math.isfinite(hacc) and hacc > 0:
            self._pending.append((t, e, n, u, hacc, fixed))

    def add_course(self, t, speed_mps, course_deg):
        """GNSS velocity: speed and direction of travel (true, clockwise)."""
        if math.isfinite(course_deg) and speed_mps >= self.p.course_min_speed_mps:
            self._pending_course.append((t, speed_mps, course_deg))

    def _pair_course(self, now):
        half = 0.5
        while self._pending_course:
            t, speed, course = self._pending_course[0]
            last = self.vio.last_t
            if last is not None and t + half > last and now - t < half + self.p.gnss_pair_wait_s:
                break   # VIO for this time may still come
            self._pending_course.popleft()
            s = [self.vio.at(t + d, 0.0) for d in (-half, 0.0, half)]
            if None in s or self.vio.t[0] > t - half:
                continue
            a, b = ((q[0] - p[0], q[1] - p[1]) for p, q in zip(s, s[1:]))
            v = math.hypot(a[0] + b[0], a[1] + b[1]) / (2 * half)
            turn = wrap180(math.degrees(math.atan2(*b) - math.atan2(*a)))
            if abs(v - speed) > 0.3 * speed + 0.1 or abs(turn) > self.p.course_max_turn_deg:
                continue   # GNSS and VIO do not see the same motion, or turning
            vio_course = math.degrees(math.atan2(a[0] + b[0], a[1] + b[1]))
            sigma = math.degrees(math.atan2(self.p.course_speed_noise_mps, speed))
            self._course.add(t, wrap180(course - vio_course), max(3.0, sigma))
            self._course_n += 1
            self._course_t = t

    def _pair_compass(self, now):
        last = self.vio.last_t
        while self._pending_compass:
            source, t, heading, sigma = self._pending_compass[0]
            if last is not None and t > last and now - t < self.p.gnss_pair_wait_s:
                break   # VIO for this time may still come
            self._pending_compass.popleft()
            s = self.vio.at(t, self.p.vio_max_extrap_s)
            if s is not None:
                self.add_compass(source, t, heading, sigma, s[3])

    def _pair_pending(self, now):
        last = self.vio.last_t
        while self._pending:
            t, e, n, u, hacc, fixed = self._pending[0]
            if last is not None and t > last and now - t < self.p.gnss_pair_wait_s:
                break   # VIO for this time may still come
            self._pending.popleft()
            s = self.vio.at(t, self.p.vio_max_extrap_s)
            if s is not None:
                pair = Pair(t, s[0], s[1], s[2], s[3], e, n, u, hacc, fixed)
                self.pairs.append(pair)
                self._new_pairs.append(pair)
        keep = self.p.traj_window_s
        while self.pairs and self.pairs[0].t < now - keep:
            self.pairs.popleft()

    # ---- geometry ----------------------------------------------------------------------------
    def body_heading(self, theta, vio_yaw):
        return theta + vio_yaw - self.p.camera_yaw_on_body_deg

    def _camera_enu(self, pairs, theta):
        """Camera ENU positions of the pairs (antenna + lever arm), numpy arrays e, n, u."""
        fwd, right, up = self.p.antenna_to_camera
        e = np.array([p.e for p in pairs])
        n = np.array([p.n for p in pairs])
        u = np.array([p.u for p in pairs]) + up
        if (fwd or right) and math.isfinite(theta):
            h = np.radians(theta + np.array([p.yaw for p in pairs]) - self.p.camera_yaw_on_body_deg)
            e = e + fwd * np.sin(h) + right * np.cos(h)
            n = n + fwd * np.cos(h) - right * np.sin(h)
        return e, n, u

    def _trajectory(self, now, theta_guess):
        """(theta, sigma, span) from the RTK track vs the VIO track; theta None if not enough."""
        pts = [p for p in self.pairs
               if p.fixed and now - p.t <= self.p.traj_window_s
               and p.hacc <= self.p.traj_max_hacc_m]
        if len(pts) < 2:
            return None, None, 0.0
        r = np.array([p.r for p in pts])
        f = np.array([p.f for p in pts])
        sub = slice(None, None, max(1, len(pts) // 200))
        rs, fs = r[sub], f[sub]
        span = float(np.sqrt(((rs[:, None] - rs[None, :]) ** 2
                              + (fs[:, None] - fs[None, :]) ** 2).max()))
        if len(pts) < self.p.traj_min_pairs or span < self.p.traj_min_span_m:
            return None, None, span
        hacc = np.array([p.hacc for p in pts])
        w = 1.0 / np.maximum(hacc, 0.01) ** 2
        rc, fc = r - np.average(r, weights=w), f - np.average(f, weights=w)
        theta = theta_guess if theta_guess is not None and math.isfinite(theta_guess) else math.nan
        for _ in range(3):   # the lever arm depends on theta
            e, n, _u = self._camera_enu(pts, theta)
            ec, nc = e - np.average(e, weights=w), n - np.average(n, weights=w)
            # (e, n) = Rot(phi) (r, f) with Rot the usual counter-clockwise rotation; theta = -phi
            phi = math.atan2(float(np.sum(w * (rc * nc - fc * ec))),
                             float(np.sum(w * (rc * ec + fc * nc))))
            theta = -math.degrees(phi)
        de, dn = rotate(theta, rc, fc)
        rms = math.sqrt(float(np.average((ec - de) ** 2 + (nc - dn) ** 2, weights=w)))
        spread = math.sqrt(float(np.average(rc ** 2 + fc ** 2, weights=w)))
        noise = max(rms, float(np.average(hacc, weights=w)))
        sigma = math.degrees(math.atan2(noise, spread))
        return wrap180(theta), sigma, span

    def _drift(self, theta_sigma):
        """Position uncertainty per metre of VIO travel."""
        return self.p.vio_drift_frac + math.radians(theta_sigma)

    def _update_position(self, theta, theta_sigma):
        """Camera position: carried by the VIO motion, corrected by GNSS. RTK FIX corrects it at
        once. Other fixes set it at first, then only when they are clearly more accurate than the
        estimate or after unfixed_step_m of travel, so it does not follow the wander of the GNSS
        while the camera stands still. False while there is no position."""
        while self._new_pairs:
            p = self._new_pairs.popleft()
            if p.hacc > self.p.pos_max_hacc_m:
                continue
            e, n, u = (float(a[0]) for a in self._camera_enu([p], theta))
            meas, here = (e, n, u), (p.r, p.f, p.z)
            sigma = p.hacc if p.fixed else max(p.hacc, self.p.unfixed_min_sigma_m)
            if self._pos is None:
                self._pos, self._unfixed_at = (meas, here, sigma, p.t), here
                continue
            (pe, pn, pu), (r0, f0, z0), s0, _t = self._pos
            de, dn = rotate(theta, p.r - r0, p.f - f0)
            pred = (pe + de, pn + dn, pu + p.z - z0)
            s = s0 + math.hypot(p.r - r0, p.f - f0) * self._drift(theta_sigma)
            off = math.hypot(e - pred[0], n - pred[1])
            far = off > max(self.p.pos_reset_m, 3.0 * math.hypot(s, sigma))
            self._far = self._far + 1 if far else 0
            if self._far >= self.p.pos_reset_n:      # the VIO missed a movement
                self._pos, self._unfixed_at, self._far = (meas, here, sigma, p.t), here, 0
                continue
            k = s * s / (s * s + sigma * sigma)
            if not p.fixed and sigma >= 0.7 * s:
                if math.hypot(p.r - self._unfixed_at[0], p.f - self._unfixed_at[1]) \
                        < self.p.unfixed_step_m:
                    k = 0.0
                else:
                    k *= self.p.unfixed_weight
            if k > 0:
                pred = tuple(a + k * (b - a) for a, b in zip(pred, meas))
                s = max(math.sqrt(1.0 - k) * s, min(s, sigma))
                self._unfixed_at = here
            self._pos = (pred, here, s, p.t)
        return self._pos is not None

    # ---- solve -------------------------------------------------------------------------------
    def solve(self, now):
        self._pair_compass(now)
        self._pair_course(now)
        self._pair_pending(now)
        sol = Solution()
        prev = self.solution
        if self.vio.last_t is None or now - self.vio.last_t > self.p.vio_timeout_s:
            self.solution = sol
            return sol

        # heading
        guess = prev.theta if math.isfinite(prev.theta) else None
        theta_t, sigma_t, span = self._trajectory(now, guess)
        sol.trajectory_span = span
        if self._held_traj is not None:
            t0, theta_h, sigma0 = self._held_traj
            sigma_h = sigma0 + self.p.traj_hold_drift_deg_per_min * (now - t0) / 60.0
            # a short new track does not replace a better earlier one that agrees with it
            if theta_t is None or (sigma_t > sigma_h and abs(wrap180(theta_t - theta_h))
                                   <= self.p.gate_sigma * math.hypot(sigma_t, sigma_h)):
                theta_t, sigma_t = theta_h, sigma_h
            else:
                self._held_traj = (now, theta_t, sigma_t)
        elif theta_t is not None:
            self._held_traj = (now, theta_t, sigma_t)
        cands = {}
        if theta_t is not None:
            sol.theta_trajectory, sol.theta_trajectory_sigma = theta_t, sigma_t
            cands['trajectory'] = (theta_t, sigma_t)
        if self._course_n >= self.p.course_min_count:
            v = self._course.value(now)
            sigma_c = v[1] + self.p.traj_hold_drift_deg_per_min * max(0.0, now - self._course_t) / 60
            sol.theta_by_source['course'] = v[0]
            if theta_t is None:
                sol.theta_course, sol.theta_course_sigma = v[0], sigma_c
                cands['course'] = (v[0], sigma_c)
        ref = next(iter(cands.values()), None)
        for name, filt in sorted(self.compasses.items()):
            v = filt.value(now)
            if v is None:
                continue
            sol.theta_by_source[name] = v[0]
            if ref is not None and abs(wrap180(v[0] - ref[0])) > \
                    self.p.gate_sigma * math.hypot(v[1], ref[1]):
                continue
            cands[name] = v
        if cands:
            thetas = [c[0] for c in cands.values()]
            inv = [1.0 / max(c[1], 0.1) ** 2 for c in cands.values()]
            sol.theta = wrap180(circular_mean(thetas, inv))
            sol.theta_sigma = 1.0 / math.sqrt(sum(inv))
            # sources that disagree (e.g. two compasses without a trajectory to arbitrate):
            # the combined value is no better than half their spread
            worst = max(abs(wrap180(t - sol.theta)) for t in thetas)
            sol.theta_sigma = max(sol.theta_sigma, worst)
            sol.heading_source = '+'.join(cands)

        # translation
        if not math.isfinite(sol.theta):
            sol.state = 'waiting_heading' if self.pairs else 'waiting_gnss'
        elif self._update_position(sol.theta, sol.theta_sigma):
            (pe, pn, pu), (r0, f0, z0), sigma, t0 = self._pos
            de, dn = rotate(sol.theta, r0, f0)
            sol.t_e, sol.t_n, sol.t_u = pe - de, pn - dn, pu - z0
            _t, r1, f1, _z, _y = self.vio.latest()
            sol.position_sigma = sigma + math.hypot(r1 - r0, f1 - f0) * self._drift(sol.theta_sigma)
            sol.gnss_age = max(0.0, now - t0)
            sol.state = 'ok' if sol.gnss_age <= self.p.gnss_timeout_s else 'vio_only'
        else:
            sol.state = 'waiting_gnss'
        self.solution = sol
        return sol

    def display_transform(self):
        """(theta, sigma, t_e, t_n, from_gnss) for the phone's map, or None. The heading is the
        GNSS one (trajectory, else course) alone when there is one, else the compass value. The translation is
        re-anchored so that the camera stays at its estimated position."""
        sol = self.solution
        latest = self.vio.latest()
        if not sol.valid or latest is None:
            return None
        gnss = [(t, s) for t, s in ((sol.theta_trajectory, sol.theta_trajectory_sigma),
                                    (sol.theta_course, sol.theta_course_sigma)) if math.isfinite(t)]
        from_gnss = bool(gnss)
        theta, sigma = gnss[0] if gnss else (sol.theta, sol.theta_sigma)
        _t, r, f, _z, _yaw = latest
        ae, an = rotate(sol.theta, r, f)
        be, bn = rotate(theta, r, f)
        return theta, sigma, sol.t_e + ae - be, sol.t_n + an - bn, from_gnss

    def to_world(self, r, f, z, yaw, sol=None):
        """Camera pose in phone_map -> (e, n, u, true heading) with the current solution."""
        sol = sol or self.solution
        if not sol.valid:
            return None
        de, dn = rotate(sol.theta, r, f)
        return de + sol.t_e, dn + sol.t_n, z + sol.t_u, (sol.theta + yaw) % 360.0
