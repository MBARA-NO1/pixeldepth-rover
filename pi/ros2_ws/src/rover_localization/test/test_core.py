"""Aligner on synthetic data: a rover driving with a known phone_map -> ENU transform."""
import math
import random

import pytest

from rover_localization.core import Aligner, Params, rotate, wrap180, VioTrack, HeadingFilter

THETA = 37.0          # true heading of the phone_map forward axis
T_E, T_N, T_U = 12.0, -5.0, 30.0
LEVER = (0.30, 0.0, 0.25)   # antenna_to_camera: forward, right, up


def world(r, f, z, yaw, theta=THETA):
    de, dn = rotate(theta, r, f)
    return de + T_E, dn + T_N, z + T_U, (theta + yaw) % 360


def drive(al, seconds, hacc=0.02, gnss_noise=0.0, compass=None, speed=0.5, rng=None,
          gnss=True, t0=0.0, path='arc'):
    """VIO 10 Hz, GNSS 1 Hz (antenna = camera - lever), optional compass 10 Hz."""
    rng = rng or random.Random(1)
    for k in range(int(seconds * 10)):
        t = t0 + k / 10.0
        if path == 'arc':   # drive forward while turning slowly to the right
            yaw = 20.0 * math.sin(t / 15.0)
            r = speed * t * math.sin(math.radians(yaw / 2))
            f = speed * t * math.cos(math.radians(yaw / 2))
        else:               # stand still
            r, f, yaw = 0.0, 0.0, 0.0
        z = 0.4
        al.add_vio(t, r, f, z, yaw)
        e, n, u, hdg = world(r, f, z, yaw)
        if compass is not None:
            name, bias, sigma = compass
            al.add_compass(name, t, hdg + bias + rng.gauss(0, sigma), sigma)
        if gnss and k % 10 == 0:
            fwd, right, up = LEVER
            h = math.radians(hdg)
            ae = e - fwd * math.sin(h) - right * math.cos(h) + rng.gauss(0, gnss_noise)
            an = n - fwd * math.cos(h) + right * math.sin(h) + rng.gauss(0, gnss_noise)
            al.add_gnss(t, ae, an, u - up, hacc)
        if k % 5 == 0:
            al.solve(t)
    return al.solve(t0 + seconds)


def params(**kw):
    return Params(antenna_to_camera=LEVER, **kw)


def test_rotate_convention():
    # theta 90: phone forward points east, phone right points south
    e, n = rotate(90.0, 0.0, 1.0)
    assert e == pytest.approx(1.0) and n == pytest.approx(0.0, abs=1e-12)
    e, n = rotate(90.0, 1.0, 0.0)
    assert e == pytest.approx(0.0, abs=1e-12) and n == pytest.approx(-1.0)


def test_vio_interpolation_and_gap():
    v = VioTrack(100, 0.5)
    v.add(0.0, 0, 0, 0, 350.0)
    v.add(0.2, 2, 0, 0, 10.0)
    r, f, z, yaw = v.at(0.1, 0.2)
    assert r == pytest.approx(1.0) and wrap180(yaw) == pytest.approx(0.0)
    v.add(5.0, 9, 0, 0, 0.0)
    assert v.at(2.5, 0.2) is None          # inside a gap
    assert v.at(5.1, 0.2)[0] == 9          # small extrapolation
    assert v.at(6.0, 0.2) is None


def test_heading_filter_wraps():
    h = HeadingFilter(10, 2)
    for k in range(50):
        h.add(k * 0.1, 179.0 if k % 2 else -179.0, 5.0)
    theta, sigma = h.value(5.0)
    assert abs(wrap180(theta - 180.0)) < 0.1
    assert sigma == pytest.approx(5.0, abs=0.5)
    assert h.value(10.0) is None           # stale


def test_waiting_states():
    al = Aligner(params())
    assert al.solve(0).state == 'waiting_phone'
    al.add_vio(0.0, 0, 0, 0, 0)
    assert al.solve(0.0).state == 'waiting_gnss'


def test_compass_only_then_position():
    al = Aligner(params())
    sol = drive(al, 4, hacc=1.5, gnss_noise=0.0, compass=('witmotion', 0.0, 3.0), speed=0.0)
    assert sol.state == 'ok'
    assert sol.heading_source == 'witmotion'
    assert abs(wrap180(sol.theta - THETA)) < 2.0
    e, n, u, hdg = al.to_world(0.0, 0.0, 0.4, 0.0)
    assert (e, n, u) == pytest.approx((T_E, T_N, T_U + 0.4), abs=0.05)
    assert hdg == pytest.approx(THETA, abs=2.0)


def test_trajectory_beats_biased_compass():
    al = Aligner(params())
    # compass 6 deg off (mount offset not calibrated): trajectory must take over after driving
    sol = drive(al, 40, hacc=0.02, gnss_noise=0.01, compass=('witmotion', 6.0, 2.0))
    assert sol.trajectory_span > 5.0
    assert abs(wrap180(sol.theta_trajectory - THETA)) < 0.5
    assert sol.heading_source == 'trajectory'        # biased compass gated out
    assert sol.theta_by_source['witmotion'] == pytest.approx(THETA + 6.0, abs=1.0)
    assert abs(wrap180(sol.theta - THETA)) < 0.5
    r, f, z, yaw = al.vio.latest()[1:]
    e, n, u, _ = al.to_world(r, f, z, yaw)
    te, tn, tu, _ = world(r, f, z, yaw)
    assert math.hypot(e - te, n - tn) < 0.05 and u == pytest.approx(tu, abs=0.05)


def test_trajectory_without_compass_and_hold_when_stopped():
    al = Aligner(params(traj_window_s=60))
    sol = drive(al, 40, hacc=0.02, gnss_noise=0.01)
    assert sol.heading_source == 'trajectory'
    sigma0 = sol.theta_trajectory_sigma
    # stand still for longer than the window: the fit is held with a growing sigma
    al2_t0 = 40.1
    for k in range(int(120 * 10)):
        t = al2_t0 + k / 10.0
        al.add_vio(t, *al.vio.latest()[1:])
    sol = al.solve(al2_t0 + 120)
    assert sol.heading_source == 'trajectory'
    assert sol.theta_trajectory_sigma > sigma0
    assert sol.state == 'vio_only'


def test_float_gnss_not_used_for_trajectory():
    al = Aligner(params())
    sol = drive(al, 40, hacc=1.5, gnss_noise=0.5, compass=('phone_compass', 0.0, 10.0))
    assert math.isnan(sol.theta_trajectory)
    assert sol.heading_source == 'phone_compass'
    assert sol.state == 'ok'
    assert 1.5 <= sol.position_sigma < 1.7      # hacc + travel since the last fix


def test_vio_only_keeps_position():
    al = Aligner(params())
    drive(al, 40, hacc=0.02, gnss_noise=0.01)
    t_e = al.solution.t_e
    # GNSS lost while still driving the same arc
    sol = drive(al, 0, gnss=False)
    for k in range(400, 800):
        t = k / 10.0
        yaw = 20.0 * math.sin(t / 15.0)
        al.add_vio(t, 0.5 * t * math.sin(math.radians(yaw / 2)),
                   0.5 * t * math.cos(math.radians(yaw / 2)), 0.4, yaw)
    sol = al.solve(80.0)
    assert sol.state == 'vio_only'
    assert sol.t_e == pytest.approx(t_e, abs=0.05)
    assert sol.gnss_age > 30
    r, f, z, yaw = al.vio.latest()[1:]
    e, n, _u, _h = al.to_world(r, f, z, yaw)
    te, tn, _tu, _th = world(r, f, z, yaw)
    assert math.hypot(e - te, n - tn) < 0.1


def test_disagreeing_compasses_raise_sigma():
    al = Aligner(params())
    for k in range(30):
        t = k / 10.0
        al.add_vio(t, 0.0, 0.0, 0.4, 0.0)
        al.add_compass('witmotion', t, 40.0, 5.0)
        al.add_compass('phone_compass', t, 80.0, 10.0)
    sol = al.solve(3.0)
    assert sol.heading_source == 'phone_compass+witmotion'
    assert sol.theta == pytest.approx(48.0, abs=1.0)
    assert sol.theta_sigma >= 30.0


def test_phone_lost():
    al = Aligner(params())
    drive(al, 4, hacc=1.5, compass=('witmotion', 0.0, 3.0), speed=0.0)
    assert al.solve(4.0).state == 'ok'
    assert al.solve(10.0).state == 'waiting_phone'


def test_display_transform_prefers_gnss_heading():
    # compass 12 deg off: the phone's map gets the RTK-track heading, not the blend
    al = Aligner(params())
    drive(al, 60, compass=('phone_compass', 12.0, 10.0))
    theta, sigma, t_e, t_n, from_gnss = al.display_transform()
    assert from_gnss and theta == al.solution.theta_trajectory
    assert wrap180(theta - THETA) == pytest.approx(0.0, abs=0.5) and sigma < 2.0
    _t, r, f, z, yaw = al.vio.latest()
    de, dn = rotate(theta, r, f)           # the camera itself does not move
    e, n, _u, _h = al.to_world(r, f, z, yaw)
    assert (de + t_e, dn + t_n) == pytest.approx((e, n), abs=1e-9)


def test_display_transform_provisional_and_missing():
    al = Aligner(params())
    assert al.display_transform() is None
    drive(al, 20, compass=('phone_compass', 0.0, 10.0), path='still')
    theta, _sigma, _e, _n, from_gnss = al.display_transform()
    assert not from_gnss and theta == al.solution.theta


def wander(al, seconds, fixed, t0=0.0, speed=0.0, hacc=0.05, rate=0.07):
    """GNSS wandering east at `rate` m/s while the VIO drives forward at `speed`."""
    for k in range(int(seconds * 10)):
        t = t0 + k / 10.0
        f = speed * (t - t0)
        al.add_vio(t, 0.0, f, 0.4, 0.0)
        al.add_compass('witmotion', t, 0.0, 5.0)
        if k % 10 == 0:
            al.add_gnss(t, rate * (t - t0), f, 0.0, hacc, fixed=fixed)
        if k % 5 == 0:
            al.solve(t)
    return al.solve(t0 + seconds)


def test_float_wander_does_not_move_a_standing_camera():
    al = Aligner()
    sol = wander(al, 60, fixed=False)      # 4 m of wander with a claimed 5 cm
    assert math.hypot(sol.t_e, sol.t_n) < 0.05
    assert sol.state == 'ok' and sol.position_sigma >= 1.5


def test_fix_corrects_at_once_after_float():
    al = Aligner()
    wander(al, 20, fixed=False)
    for k in range(3):
        al.add_vio(21.0 + k, 0.0, 0.0, 0.4, 0.0)
        al.add_compass('witmotion', 21.0 + k, 0.0, 5.0)
        al.add_gnss(21.0 + k, 3.0, -2.0, 0.0, 0.02, fixed=True)
        sol = al.solve(21.0 + k)
    assert (sol.t_e, sol.t_n) == pytest.approx((3.0, -2.0), abs=0.01)
    assert sol.position_sigma < 0.05


def test_float_gives_no_trajectory_heading_but_position_follows_vio():
    al = Aligner()
    sol = wander(al, 30, fixed=False, speed=0.5)
    assert math.isnan(sol.theta_trajectory)
    e, n, _u, _h = al.to_world(0.0, 15.0, 0.4, 0.0)
    assert n == pytest.approx(15.0, abs=0.1) and abs(e) < 1.5   # GNSS: 2.1


def test_missed_movement_restarts_from_gnss():
    al = Aligner()
    wander(al, 10, fixed=False, rate=0.0)
    for k in range(400):
        t = 10.0 + k / 10.0
        al.add_vio(t, 0.0, 0.0, 0.4, 0.0)
        al.add_compass('witmotion', t, 0.0, 5.0)
        if k % 10 == 0:
            al.add_gnss(t, 25.0, 0.0, 0.0, 2.0, fixed=False)
            sol = al.solve(t)
    assert sol.t_e == pytest.approx(25.0, abs=0.1)


def test_compass_waits_for_the_vio_of_its_time():
    # turning at 40 deg/s; the VIO arrives 0.15 s after the compass reading of the same time
    al = Aligner()
    for k in range(60):
        t = k / 10.0
        al.add_compass('witmotion', t, 30.0 + 40.0 * t, 5.0)
        if k >= 2:
            tv = t - 0.15
            al.add_vio(tv, 0.0, 0.0, 0.4, 40.0 * tv)
        if k % 5 == 0:
            al.solve(t)
    sol = al.solve(5.9)
    assert sol.theta_by_source['witmotion'] == pytest.approx(30.0, abs=0.3)


def travel(al, seconds, vio_dir, yaw, theta=THETA, speed=0.5, t0=0.0, noise=0.05, vio_scale=1.0):
    """Straight travel along vio_dir (deg, in phone_map) with the phone facing yaw; float GNSS."""
    rng = random.Random(4)
    a, b = math.radians(vio_dir), math.radians(theta + vio_dir)
    for k in range(int(seconds * 10)):
        t = t0 + k / 10.0
        d = vio_scale * speed * (t - t0)
        al.add_vio(t, d * math.sin(a), d * math.cos(a), 0.4, yaw)
        al.add_compass('witmotion', t, theta + yaw + 115.0, 20.0)      # mounted the wrong way
        if k % 10 == 0:
            ve = speed * math.sin(b) + rng.gauss(0, noise)
            vn = speed * math.cos(b) + rng.gauss(0, noise)
            al.add_course(t, math.hypot(ve, vn), math.degrees(math.atan2(ve, vn)))
            al.add_gnss(t, 0.0, 0.0, 0.0, 2.0, fixed=False)
        if k % 5 == 0:
            al.solve(t)
    return al.solve(t0 + seconds)


@pytest.mark.parametrize('vio_dir,yaw', [(0.0, 0.0), (90.0, 0.0), (180.0, 0.0), (-40.0, 70.0)])
def test_course_gives_heading_without_fix(vio_dir, yaw):
    # forward, sideways, reversing, phone turned away from the travel
    al = Aligner()
    sol = travel(al, 8, vio_dir, yaw)
    assert sol.heading_source == 'course' and math.isnan(sol.theta_trajectory)
    assert wrap180(sol.theta - THETA) == pytest.approx(0.0, abs=5.0)
    theta, _s, _e, _n, from_gnss = al.display_transform()
    assert from_gnss and theta == sol.theta_course


def test_course_not_used_when_vio_and_gnss_disagree_or_still():
    assert travel(Aligner(), 8, 0.0, 0.0, vio_scale=0.0).heading_source == 'witmotion'
    assert travel(Aligner(), 8, 0.0, 0.0, speed=0.05, noise=0.02).heading_source == 'witmotion'


def test_two_metres_with_fix_are_enough_and_do_not_replace_a_better_track():
    al = Aligner(params())
    drive(al, 6, hacc=0.014, gnss_noise=0.01)
    assert abs(wrap180(al.solution.theta_trajectory - THETA)) < 2.0
    al = Aligner(params(traj_window_s=20))
    drive(al, 40, hacc=0.014, gnss_noise=0.005)
    good = al.solution.theta_trajectory_sigma
    for k in range(400):    # stop until the long track has left the window
        al.add_vio(40.1 + k / 10.0, *al.vio.latest()[1:])
    assert al.solve(80.0).theta_trajectory_sigma < good + 1.0
