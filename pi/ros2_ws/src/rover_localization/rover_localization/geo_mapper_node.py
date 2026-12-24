"""geo_mapper: the geo map (PHONE_PI_INTERFACE.md 7): RTK track, phone obstacles, ArUco markers.

Subscribes
  gnss/status           rover_interfaces/GnssStatus         track: one row per GNSS solution
  phone/obstacles       phone_interfaces/ObstacleArray      obstacles in phone_map
  phone/markers         phone_interfaces/MarkerArray        ArUco markers in phone_map
  localization/status   rover_interfaces/LocalizationStatus map_epoch and quality of the transform
  localization/datum    sensor_msgs/NavSatFix               ENU origin of the localizer (latched)
  tf enu -> phone_map   from the localizer (mode:=phone)
Publishes
  map/status    std_msgs/String  JSON summary (recording, dir, points, objects, ...), 1 Hz, latched
Services
  map/start     std_srvs/Trigger  start a new recording in <output_dir>/<YYYYmmdd_HHMMSS>/
  map/stop      std_srvs/Trigger  stop and write the final files
Files: track_map.py (track) and geo_objects.py (obstacles, markers). Everything is stored in the
recording's own ENU frame (origin: its first point), so a localizer restart with another datum
does not mix frames. Phone snapshots are used only while the transform is trustworthy (same
map_epoch, state ok/vio_only, heading and position uncertainty below the limits); the others
are counted by reason in info.json.
"""
import json
import math
import signal
import time

import rclpy
from phone_interfaces.msg import MarkerArray, ObstacleArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rover_interfaces.msg import GnssStatus, LocalizationStatus
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .geo import EnuFrame
from .geo_objects import ObjectRecorder, phone_to_enu
from .track_map import TrackRecorder


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def tf_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


class GeoMapper(Node):
    def __init__(self):
        super().__init__('geo_mapper')
        p = self.declare_parameter
        self._rec = TrackRecorder(
            output_dir=p('output_dir', '~/maps').value,
            min_step_m=p('min_step_m', 0.05).value,
            max_hacc_m=p('max_hacc_m', 1.0).value,
            gap_s=p('gap_s', 3.0).value)
        self._radius = p('obstacle_radius_m', 0.5).value
        self._min_obs = p('obstacle_min_observations', 3).value
        self._max_theta_sigma = p('max_theta_sigma_deg', 15.0).value
        self._max_pos_sigma = p('max_position_sigma_m', 1.0).value
        self._tf_max_age = p('tf_max_age_s', 1.0).value
        self._enu_frame_id = p('enu_frame_id', 'enu').value
        self._phone_frame_id = p('phone_frame_id', 'phone_map').value
        save_period = p('save_period_s', 5.0).value

        self._objects = None          # ObjectRecorder of the current/last recording
        self._datum = None            # EnuFrame of the localizer
        self._loc = None              # (LocalizationStatus, monotonic time)
        self._rec.extra_info = lambda: (
            {'objects': self._objects.summary()} if self._objects is not None else {})

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self.create_publisher(String, 'map/status', latched)
        self.create_subscription(GnssStatus, 'gnss/status', self._on_gnss, 10)
        self.create_subscription(ObstacleArray, 'phone/obstacles', self._on_obstacles, 10)
        self.create_subscription(MarkerArray, 'phone/markers', self._on_markers, 10)
        self.create_subscription(LocalizationStatus, 'localization/status', self._on_loc, 10)
        self.create_subscription(NavSatFix, 'localization/datum', self._on_datum, latched)
        self.create_service(Trigger, 'map/start', self._srv_start)
        self.create_service(Trigger, 'map/stop', self._srv_stop)
        self.create_timer(save_period, self._save)
        self.create_timer(1.0, self._publish)
        if p('autostart', False).value:
            self._start()
        self._publish()

    # ---- inputs ----
    def _on_gnss(self, m):
        t = stamp_s(m.header.stamp) or time.time()
        self._rec.add(t, m.lat_deg, m.lon_deg, m.height_m, m.rtk, m.h_acc_m,
                      fix_type=m.fix_type, num_sv=m.num_sv, h_msl=m.h_msl_m, v_acc=m.v_acc_m,
                      speed=m.ground_speed_mps, course=m.heading_motion_deg,
                      rtcm_age=m.rtcm_age_s)

    def _on_loc(self, msg):
        self._loc = (msg, time.monotonic())

    def _on_datum(self, msg):
        if math.isfinite(msg.latitude):
            self._datum = EnuFrame(msg.latitude, msg.longitude, msg.altitude)

    def _transform(self, stamp, epoch):
        """(tf tuple, (theta_sigma, position_sigma)) for a phone snapshot, or None + reason."""
        if self._datum is None:
            return None, 'no_datum'
        if self._loc is None or time.monotonic() - self._loc[1] > 2.0:
            return None, 'no_localizer'
        loc = self._loc[0]
        if loc.map_epoch != epoch:
            return None, 'map_epoch_mismatch'
        if loc.state not in ('ok', 'vio_only'):
            return None, f'localizer_{loc.state}'
        if not loc.theta_sigma_deg <= self._max_theta_sigma:
            return None, 'heading_uncertain'
        if not loc.position_sigma_m <= self._max_pos_sigma:
            return None, 'position_uncertain'
        try:
            tr = self._tf_buffer.lookup_transform(self._enu_frame_id, self._phone_frame_id,
                                                  Time.from_msg(stamp))
        except TransformException:
            try:        # observation newer than the last transform: take the latest if close
                tr = self._tf_buffer.lookup_transform(self._enu_frame_id, self._phone_frame_id,
                                                      Time())
            except TransformException:
                return None, 'no_transform'
            if abs(stamp_s(tr.header.stamp) - stamp_s(stamp)) > self._tf_max_age:
                return None, 'no_transform'
        tt = tr.transform.translation
        return ((tt.x, tt.y, tt.z, tf_yaw(tr.transform.rotation)),
                (loc.theta_sigma_deg, loc.position_sigma_m)), None

    def _to_map(self, e, n, u):
        """Localizer ENU -> this recording's ENU (via lat/lon)."""
        lat, lon, h = self._datum.to_lla(e, n, u)
        return self._rec.ensure_frame(lat, lon, h).to_enu(lat, lon, h)

    def _usable(self, msg):
        if not self._rec.recording or self._objects is None:
            return None, None
        res, reason = self._transform(msg.header.stamp, msg.phone.map_epoch)
        if res is None:
            self._objects.reject(reason)
        return res, stamp_s(msg.header.stamp)

    def _on_obstacles(self, msg):
        res, t = self._usable(msg)
        if res is None:
            return
        tf, quality = res
        cam = msg.camera.position
        items = []
        for o in msg.obstacles:
            e, n, u = self._to_map(*phone_to_enu(o.position.x, o.position.y, o.position.z, tf))
            rng = o.distance_m if math.isfinite(o.distance_m) and o.distance_m > 0 else \
                math.hypot(o.position.x - cam.x, o.position.y - cam.y)
            items.append((e, n, u, rng, o.width_m, o.length_m, o.height_m))
        self._objects.add_obstacles(t, msg.phone.map_epoch, items, quality)

    def _on_markers(self, msg):
        res, t = self._usable(msg)
        if res is None:
            return
        tf, quality = res
        cam = msg.camera.position
        items = []
        for m in msg.markers:
            e, n, u = self._to_map(*phone_to_enu(m.position.x, m.position.y, m.position.z, tf))
            rng = math.hypot(m.position.x - cam.x, m.position.y - cam.y)
            items.append((m.id, e, n, u, rng, m.observations, m.spread_m))
        self._objects.add_markers(t, msg.phone.map_epoch, items, quality)

    # ---- recording ----
    def _start(self):
        path = self._rec.start(time.time())
        self._objects = ObjectRecorder(path, lambda e, n, u: self._rec.frame.to_lla(e, n, u),
                                       radius_m=self._radius, min_obs=self._min_obs)
        self.get_logger().info(f'recording to {path}')
        return path

    def _stop(self):
        path = self._rec.stop(time.time())
        if path and self._objects is not None:
            self._objects.close()
        return path

    def _srv_start(self, req, res):
        try:
            if self._rec.recording:
                self._stop()
            res.message = self._start()
            res.success = True
        except OSError as e:
            res.success, res.message = False, str(e)
            self.get_logger().error(f'cannot start: {e}')
        self._publish()
        return res

    def _srv_stop(self, req, res):
        path = self._stop()
        res.success, res.message = path is not None, path or 'not recording'
        if path:
            s = self._rec.summary()
            o = s.get('objects', {})
            self.get_logger().info(
                f'saved {path}: {s["points"]} points, {s["length_m"]} m, fixed '
                f'{s["counts"]["fixed"]} float {s["counts"]["float"]} other '
                f'{s["counts"]["other"]}; obstacles {o.get("obstacles_confirmed", 0)}, '
                f'markers {o.get("markers", [])}')
        self._publish()
        return res

    def _save(self):
        if self._rec.recording:
            try:
                self._rec.save()
                if self._objects is not None:
                    self._objects.save()
            except OSError as e:
                self.get_logger().error(f'save failed: {e}')

    def _publish(self):
        s = self._rec.summary()
        if self._objects is not None:     # for the monitor's map, in the recording's ENU
            s['map_obstacles'] = [
                [round(c.mean.pos[0], 3), round(c.mean.pos[1], 3), round(c.width, 2),
                 round(c.length, 2), c.count, c.id] for c in self._objects.obstacles.confirmed()]
            s['map_markers'] = [
                [m.id, round(m.mean.pos[0], 3), round(m.mean.pos[1], 3),
                 round(m.mean.sigma, 3)] for m in self._objects.markers.markers.values()]
        self._pub.publish(String(data=json.dumps(s)))

    def shutdown(self):
        if self._rec.recording:
            self.get_logger().info(f'saved {self._stop()}')


def _interrupt_once(signum, frame):
    """Ctrl-C under ros2 launch arrives twice (from the terminal and from launch). Only the first
    one interrupts; the second would abort the final save."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    raise KeyboardInterrupt


def main(args=None):
    signal.signal(signal.SIGINT, _interrupt_once)   # before init: rclpy's handler calls this one
    rclpy.init(args=args)
    node = GeoMapper()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
