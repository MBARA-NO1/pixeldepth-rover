"""Self-localization: phone VIO (ARCore) + RTK GNSS + compasses -> camera pose in ENU and lat/lon.

Estimates the phone_map -> ENU transform of PHONE_PI_INTERFACE.md 6.3 for the current map_epoch
(rover_localization.core.Aligner) and applies it to every phone pose.

Subscribes
  phone/pose             geometry_msgs/PoseStamped        VIO camera pose (phone_map, REP-103)
  phone/compass_heading  phone_interfaces/CompassHeading  phone compass + VIO yaw of the frame
  phone/map_epoch        phone_interfaces/MapEpoch        new epoch -> start the estimate again
  compass/reading        rover_interfaces/CompassReading  WitMotion heading of the rover
  fix                    sensor_msgs/NavSatFix            antenna position (h_acc from covariance)
  gnss/status            rover_interfaces/GnssStatus      RTK state and satellites, for pi/status
Publishes
  localization/pose      geometry_msgs/PoseStamped  camera pose in "enu" (x east, y north, z up)
  localization/fix       sensor_msgs/NavSatFix      camera lat/lon, covariance from the estimate
  localization/status    rover_interfaces/LocalizationStatus  (2 Hz)
  localization/datum     sensor_msgs/NavSatFix      ENU origin, latched
  pi/status              phone_interfaces/PiStatus  shown on the phone (1 Hz)
  phone/geo_transform    phone_interfaces/GeoTransform  places the phone's map in ENU (2 Hz)
  tf enu -> phone_map
"""
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from phone_interfaces.msg import CompassHeading, GeoTransform, MapEpoch, PiStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rover_interfaces.msg import CompassReading, GnssStatus, LocalizationStatus
from sensor_msgs.msg import NavSatFix, NavSatStatus
from tf2_ros import TransformBroadcaster

from .core import Aligner, Params, wrap180
from .geo import EnuFrame


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_quaternion(yaw_rad):
    return 0.0, 0.0, math.sin(yaw_rad / 2), math.cos(yaw_rad / 2)


def ros_yaw_deg(q):
    return math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))


class LocalizerNode(Node):
    def __init__(self):
        super().__init__('localizer')
        p = self.declare_parameter
        self._params = Params(
            antenna_to_camera=tuple(p('antenna_to_camera', [0.0, 0.0, 0.0]).value),
            camera_yaw_on_body_deg=p('camera_yaw_on_body_deg', 0.0).value,
            traj_max_hacc_m=p('trajectory_max_hacc_m', 0.20).value,
            traj_min_span_m=p('trajectory_min_span_m', 2.0).value,
            course_min_speed_mps=p('course_min_speed_mps', 0.3).value,
            traj_window_s=p('trajectory_window_s', 120.0).value,
            pos_max_hacc_m=p('position_max_hacc_m', 10.0).value,
            unfixed_min_sigma_m=p('unfixed_min_sigma_m', 1.5).value,
            compass_tau_s=p('compass_tau_s', 10.0).value,
        )
        self._use_witmotion = p('use_witmotion', True).value
        self._use_phone = p('use_phone_compass', True).value
        self._wit_sigma = p('witmotion_sigma_deg', 5.0).value
        self._wit_disturbed_sigma = p('witmotion_disturbed_sigma_deg', 20.0).value
        self._phone_min_sigma = p('phone_compass_min_sigma_deg', 10.0).value
        self._phone_min_status = p('phone_compass_min_status', 2).value
        self._decl = p('declination_deg', -8.4).value
        self._fallback_hacc = p('fallback_hacc_m', 5.0).value
        datum = p('datum', [math.nan, math.nan, math.nan]).value
        self._enu_frame_id = p('enu_frame_id', 'enu').value
        self._phone_frame_id = p('phone_frame_id', 'phone_map').value

        self._frame = EnuFrame(*datum) if all(math.isfinite(v) for v in datum) else None
        self._epoch = None
        self._aligner = Aligner(self._params)
        self._gnss_status = None
        self._held_fix = None      # waits for the gnss/status of the same epoch (RTK state)
        self._last_log = 0.0
        self._last_pi_status = 0.0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub_pose = self.create_publisher(PoseStamped, 'localization/pose', 10)
        self._pub_fix = self.create_publisher(NavSatFix, 'localization/fix', 10)
        self._pub_status = self.create_publisher(LocalizationStatus, 'localization/status', 10)
        self._pub_datum = self.create_publisher(NavSatFix, 'localization/datum', latched)
        self._pub_pi = self.create_publisher(PiStatus, 'pi/status', 10)
        self._pub_geo = self.create_publisher(GeoTransform, 'phone/geo_transform', 10)
        self._tf = TransformBroadcaster(self)
        if self._frame is not None:
            self._publish_datum()

        self.create_subscription(PoseStamped, 'phone/pose', self._on_pose, 50)
        self.create_subscription(CompassHeading, 'phone/compass_heading', self._on_phone_compass, 50)
        self.create_subscription(MapEpoch, 'phone/map_epoch', self._on_epoch, latched)
        self.create_subscription(CompassReading, 'compass/reading', self._on_witmotion, 50)
        self.create_subscription(NavSatFix, 'fix', self._on_fix, 10)
        self.create_subscription(GnssStatus, 'gnss/status', self._on_gnss_status, 10)
        self.create_timer(0.5, self._on_timer)

    # ---- epoch ----
    def _set_epoch(self, epoch, reason):
        if epoch == self._epoch:
            return
        self.get_logger().info(f'map_epoch {self._epoch} -> {epoch} ({reason}): '
                               'estimating phone_map -> ENU again')
        self._epoch = epoch
        self._aligner = Aligner(self._params)

    def _on_epoch(self, msg):
        self._set_epoch(msg.map_epoch, msg.reason)

    # ---- inputs ----
    def _on_pose(self, msg):
        q = msg.pose.orientation
        pos = msg.pose.position
        r, f, z = -pos.y, pos.x, pos.z
        yaw = -ros_yaw_deg(q)                    # clockwise, like the phone's yaw_deg
        t = stamp_s(msg.header.stamp)
        if not self._aligner.add_vio(t, r, f, z, yaw):
            return
        world = self._aligner.to_world(r, f, z, yaw)
        if world is None or self._frame is None:
            return
        e, n, u, heading = world
        sol = self._aligner.solution
        out = PoseStamped()
        out.header.stamp, out.header.frame_id = msg.header.stamp, self._enu_frame_id
        out.pose.position.x, out.pose.position.y, out.pose.position.z = e, n, u
        (out.pose.orientation.x, out.pose.orientation.y, out.pose.orientation.z,
         out.pose.orientation.w) = yaw_quaternion(math.radians(90.0 - heading))
        self._pub_pose.publish(out)

        lat, lon, h = self._frame.to_lla(e, n, u)
        fix = NavSatFix()
        fix.header.stamp, fix.header.frame_id = msg.header.stamp, 'camera'
        fix.status.status = (NavSatStatus.STATUS_GBAS_FIX if sol.state == 'ok'
                             else NavSatStatus.STATUS_FIX)
        fix.latitude, fix.longitude, fix.altitude = lat, lon, h
        s2 = sol.position_sigma ** 2
        fix.position_covariance = [s2, 0.0, 0.0, 0.0, s2, 0.0, 0.0, 0.0, 4 * s2]
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        self._pub_fix.publish(fix)

        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id = msg.header.stamp, self._enu_frame_id
        tf.child_frame_id = self._phone_frame_id
        tf.transform.translation.x, tf.transform.translation.y = sol.t_e, sol.t_n
        tf.transform.translation.z = sol.t_u
        (tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z,
         tf.transform.rotation.w) = yaw_quaternion(math.radians(90.0 - sol.theta))
        self._tf.sendTransform(tf)

    def _on_phone_compass(self, msg):
        if msg.phone.map_epoch != self._epoch:
            if self._epoch is None or msg.phone.map_epoch > self._epoch:
                self._set_epoch(msg.phone.map_epoch, 'observed')
            else:
                return
        if not self._use_phone or not msg.tracking or msg.status < self._phone_min_status:
            return
        heading = msg.true_heading_deg
        if not math.isfinite(heading):
            heading = msg.magnetic_heading_deg + self._decl
        if not math.isfinite(heading) or not math.isfinite(msg.vio_yaw_deg):
            return
        acc = msg.accuracy_deg if math.isfinite(msg.accuracy_deg) else self._phone_min_sigma
        self._aligner.add_compass('phone_compass', stamp_s(msg.header.stamp), heading,
                                  max(acc, self._phone_min_sigma), msg.vio_yaw_deg)

    def _on_witmotion(self, msg):
        if not self._use_witmotion or not math.isfinite(msg.true_heading_deg):
            return
        sigma = self._wit_disturbed_sigma if msg.disturbed else self._wit_sigma
        if sigma <= 0:      # disturbed readings switched off
            return
        camera_heading = msg.true_heading_deg + self._params.camera_yaw_on_body_deg
        self._aligner.add_compass('witmotion', stamp_s(msg.header.stamp), camera_heading,
                                  sigma)

    def _on_fix(self, msg):
        if msg.status.status < NavSatStatus.STATUS_FIX or not math.isfinite(msg.latitude):
            return
        if self._frame is None:
            self._frame = EnuFrame(msg.latitude, msg.longitude, msg.altitude)
            self.get_logger().info(f'datum {msg.latitude:.8f} {msg.longitude:.8f} '
                                   f'{msg.altitude:.3f} m')
            self._publish_datum()
        if msg.position_covariance_type != NavSatFix.COVARIANCE_TYPE_UNKNOWN \
                and msg.position_covariance[0] > 0:
            hacc = math.sqrt(0.5 * (msg.position_covariance[0] + msg.position_covariance[4]))
        else:
            hacc = self._fallback_hacc
        e, n, u = self._frame.to_enu(msg.latitude, msg.longitude, msg.altitude)
        fix = (stamp_s(msg.header.stamp), e, n, u, hacc)
        gs = self._gnss_status
        if self._held_fix is not None:
            # its status never came. A driver without gnss/status: hacc is all there is
            self._aligner.add_gnss(*self._held_fix, fixed=gs is None)
            self._held_fix = None
        if gs is not None and stamp_s(gs[0].header.stamp) == fix[0]:
            self._aligner.add_gnss(*fix, fixed=gs[0].rtk == 'fixed')
        else:
            self._held_fix = fix

    def _on_gnss_status(self, msg):
        self._gnss_status = (msg, time.monotonic())
        if msg.rtk != 'none':
            self._aligner.add_course(stamp_s(msg.header.stamp), msg.ground_speed_mps,
                                     msg.heading_motion_deg)
        if self._held_fix is not None and self._held_fix[0] == stamp_s(msg.header.stamp):
            self._aligner.add_gnss(*self._held_fix, fixed=msg.rtk == 'fixed')
            self._held_fix = None

    def _publish_datum(self):
        d = NavSatFix()
        d.header.stamp = self.get_clock().now().to_msg()
        d.header.frame_id = self._enu_frame_id
        d.latitude, d.longitude, d.altitude = (
            self._frame.lat_deg, self._frame.lon_deg, self._frame.h_m)
        self._pub_datum.publish(d)

    def _publish_geo(self, st, sol):
        g = GeoTransform(header=st.header, map_epoch=st.map_epoch, rtk=st.rtk,
                         theta_deg=math.nan, theta_sigma_deg=math.nan,
                         east_m=math.nan, north_m=math.nan,
                         position_sigma_m=math.nan, gnss_age_s=math.nan,
                         datum_lat_deg=math.nan, datum_lon_deg=math.nan,
                         camera_lat_deg=math.nan, camera_lon_deg=math.nan)
        d = self._aligner.display_transform()
        if d is not None and self._frame is not None:
            g.valid = True
            g.theta_deg, g.theta_sigma_deg, g.east_m, g.north_m, g.heading_from_gnss = d
            g.heading_source = (sol.heading_source if not g.heading_from_gnss else
                                'trajectory' if math.isfinite(sol.theta_trajectory) else 'course')
            g.position_sigma_m, g.gnss_age_s = sol.position_sigma, sol.gnss_age
            g.datum_lat_deg, g.datum_lon_deg = self._frame.lat_deg, self._frame.lon_deg
            _t, r, f, z, yaw = self._aligner.vio.latest()
            e, n, u, _h = self._aligner.to_world(r, f, z, yaw)
            g.camera_lat_deg, g.camera_lon_deg, _ = self._frame.to_lla(e, n, u)
        self._pub_geo.publish(g)

    # ---- periodic ----
    def _on_timer(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        sol = self._aligner.solve(now)
        gs = self._gnss_status[0] if self._gnss_status and \
            time.monotonic() - self._gnss_status[1] < 3.0 else None

        st = LocalizationStatus()
        st.header.stamp = self.get_clock().now().to_msg()
        st.header.frame_id = self._enu_frame_id
        st.map_epoch = self._epoch if self._epoch is not None else 0
        st.state, st.heading_source = sol.state, sol.heading_source
        st.theta_deg, st.theta_sigma_deg = sol.theta, sol.theta_sigma
        st.theta_trajectory_deg = sol.theta_trajectory
        st.theta_trajectory_sigma_deg = sol.theta_trajectory_sigma
        st.theta_witmotion_deg = sol.theta_by_source.get('witmotion', math.nan)
        st.theta_phone_compass_deg = sol.theta_by_source.get('phone_compass', math.nan)
        st.trajectory_span_m = sol.trajectory_span
        st.position_sigma_m, st.gnss_age_s = sol.position_sigma, sol.gnss_age
        st.rtk = gs.rtk if gs else 'none'
        self._pub_status.publish(st)
        self._publish_geo(st, sol)

        if now - self._last_pi_status >= 1.0:
            self._last_pi_status = now
            self._pub_pi.publish(PiStatus(
                rtk=st.rtk, h_acc_m=gs.h_acc_m if gs else math.nan,
                sats=gs.num_sv if gs else -1, heading_source=sol.heading_source or 'none',
                mapped_obstacles=-1, mapped_markers=-1))

        if time.monotonic() - self._last_log >= 10.0:
            self._last_log = time.monotonic()
            diffs = ''
            if math.isfinite(sol.theta_trajectory):
                for name, th in sorted(sol.theta_by_source.items()):
                    diffs += f' {name}-trajectory={wrap180(th - sol.theta_trajectory):+.1f}'
            srcs = ' '.join(f'{k}={v:.1f}' for k, v in sorted(sol.theta_by_source.items()))
            self.get_logger().info(
                f'[epoch {st.map_epoch}] {sol.state} rtk={st.rtk} theta={sol.theta:.1f}'
                f'±{sol.theta_sigma:.1f} ({sol.heading_source or "-"}) traj={sol.theta_trajectory:.1f}'
                f' span={sol.trajectory_span:.1f} m {srcs} pos±{sol.position_sigma:.2f} m'
                f' gnss_age={sol.gnss_age:.1f} s{diffs}')


def main(args=None):
    rclpy.init(args=args)
    node = LocalizerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
