"""Self-localization from GNSS and the WitMotion compass only (no phone).

Subscribes
  fix              sensor_msgs/NavSatFix            antenna position (h_acc from covariance)
  gnss/status      rover_interfaces/GnssStatus      RTK state, satellites (for the status)
  compass/reading  rover_interfaces/CompassReading  true heading of the rover
Publishes (rate: publish_rate_hz)
  localization/pose         geometry_msgs/PoseStamped  rover point in "enu" (x east, y north, z up)
  localization/fix          sensor_msgs/NavSatFix      rover point lat/lon
  localization/gnss_compass_status  rover_interfaces/GnssCompassStatus
  localization/datum        sensor_msgs/NavSatFix      ENU origin, latched
  pi/status                 phone_interfaces/PiStatus  (1 Hz, for the phone screen when it is used)
  tf enu -> base_link
"""
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from phone_interfaces.msg import PiStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rover_interfaces.msg import CompassReading, GnssCompassStatus, GnssStatus
from sensor_msgs.msg import NavSatFix, NavSatStatus
from tf2_ros import TransformBroadcaster

from .geo import EnuFrame
from .gnss_compass import GcParams, GnssCompassFuser


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_quaternion(yaw_rad):
    return 0.0, 0.0, math.sin(yaw_rad / 2), math.cos(yaw_rad / 2)


class GnssCompassLocalizer(Node):
    def __init__(self):
        super().__init__('gnss_compass_localizer')
        p = self.declare_parameter
        self._fz = GnssCompassFuser(GcParams(
            antenna_offset=tuple(p('antenna_offset', [0.0, 0.0, 0.0]).value),
            compass_sigma_deg=p('compass_sigma_deg', 5.0).value,
            learn_bias=p('learn_bias', True).value,
            track_min_dist_m=p('track_min_dist_m', 1.0).value,
            track_max_hacc_m=p('track_max_hacc_m', 0.10).value,
            track_max_turn_deg=p('track_max_turn_deg', 10.0).value,
        ))
        self._fallback_hacc = p('fallback_hacc_m', 5.0).value
        rate = p('publish_rate_hz', 10.0).value
        datum = p('datum', [math.nan, math.nan, math.nan]).value
        self._enu_frame_id = p('enu_frame_id', 'enu').value
        self._base_frame_id = p('base_frame_id', 'base_link').value
        self._frame = EnuFrame(*datum) if all(math.isfinite(v) for v in datum) else None
        self._gnss_status = None
        self._last_pi = 0.0
        self._last_log = 0.0
        self._last_status = 0.0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub_pose = self.create_publisher(PoseStamped, 'localization/pose', 10)
        self._pub_fix = self.create_publisher(NavSatFix, 'localization/fix', 10)
        self._pub_status = self.create_publisher(
            GnssCompassStatus, 'localization/gnss_compass_status', 10)
        self._pub_datum = self.create_publisher(NavSatFix, 'localization/datum', latched)
        self._pub_pi = self.create_publisher(PiStatus, 'pi/status', 10)
        self._tf = TransformBroadcaster(self)
        if self._frame is not None:
            self._publish_datum()
        self.create_subscription(NavSatFix, 'fix', self._on_fix, 10)
        self.create_subscription(GnssStatus, 'gnss/status', self._on_gnss_status, 10)
        self.create_subscription(CompassReading, 'compass/reading', self._on_compass, 50)
        self.create_timer(1.0 / rate, self._on_timer)

    def _on_compass(self, msg):
        if math.isfinite(msg.true_heading_deg):
            self._fz.add_compass(stamp_s(msg.header.stamp), msg.true_heading_deg, msg.disturbed)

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
        self._fz.add_gnss(stamp_s(msg.header.stamp), e, n, u, hacc)

    def _on_gnss_status(self, msg):
        self._gnss_status = (msg, time.monotonic())

    def _publish_datum(self):
        d = NavSatFix()
        d.header.stamp = self.get_clock().now().to_msg()
        d.header.frame_id = self._enu_frame_id
        d.latitude, d.longitude, d.altitude = (
            self._frame.lat_deg, self._frame.lon_deg, self._frame.h_m)
        self._pub_datum.publish(d)

    def _on_timer(self):
        now_msg = self.get_clock().now().to_msg()
        now = stamp_s(now_msg)
        s = self._fz.state(now)
        gs = self._gnss_status[0] if self._gnss_status and \
            time.monotonic() - self._gnss_status[1] < 3.0 else None
        rtk = gs.rtk if gs else 'none'

        if s.valid and self._frame is not None:
            pose = PoseStamped()
            pose.header.stamp, pose.header.frame_id = now_msg, self._enu_frame_id
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = s.e, s.n, s.u
            q = yaw_quaternion(math.radians(90.0 - s.heading))
            (pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z,
             pose.pose.orientation.w) = q
            self._pub_pose.publish(pose)

            lat, lon, h = self._frame.to_lla(s.e, s.n, s.u)
            fix = NavSatFix()
            fix.header.stamp, fix.header.frame_id = now_msg, self._base_frame_id
            fix.status.status = (NavSatStatus.STATUS_GBAS_FIX if rtk in ('float', 'fixed')
                                 else NavSatStatus.STATUS_FIX)
            fix.latitude, fix.longitude, fix.altitude = lat, lon, h
            h2 = s.h_acc ** 2
            fix.position_covariance = [h2, 0.0, 0.0, 0.0, h2, 0.0, 0.0, 0.0, 4 * h2]
            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
            self._pub_fix.publish(fix)

            tf = TransformStamped()
            tf.header.stamp, tf.header.frame_id = now_msg, self._enu_frame_id
            tf.child_frame_id = self._base_frame_id
            tf.transform.translation.x, tf.transform.translation.y = s.e, s.n
            tf.transform.translation.z = s.u
            (tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z,
             tf.transform.rotation.w) = q
            self._tf.sendTransform(tf)

        if now - self._last_status >= 0.5:
            self._last_status = now
            st = GnssCompassStatus()
            st.header.stamp, st.header.frame_id = now_msg, self._enu_frame_id
            st.state, st.rtk, st.h_acc_m, st.gnss_age_s = s.state, rtk, s.h_acc, s.gnss_age
            st.heading_deg, st.heading_sigma_deg = s.heading, s.heading_sigma
            st.heading_source = s.heading_source
            st.compass_heading_deg, st.compass_disturbed = s.compass_heading, s.compass_disturbed
            st.compass_bias_deg, st.bias_samples = s.compass_bias, s.bias_samples
            st.track_heading_deg, st.track_age_s = s.track_heading, s.track_age
            self._pub_status.publish(st)

        if now - self._last_pi >= 1.0:
            self._last_pi = now
            self._pub_pi.publish(PiStatus(
                rtk=rtk, h_acc_m=gs.h_acc_m if gs else math.nan, sats=gs.num_sv if gs else -1,
                heading_source=s.heading_source or 'none', mapped_obstacles=-1,
                mapped_markers=-1))

        if time.monotonic() - self._last_log >= 10.0:
            self._last_log = time.monotonic()
            hint = ''
            if s.bias_samples:
                hint = (f' bias={s.compass_bias:+.1f} ({s.bias_samples} segments)'
                        f' -> witmotion_compass.mount_yaw_deg += {-s.compass_bias:+.1f}')
            self.get_logger().info(
                f'{s.state} rtk={rtk} hAcc={s.h_acc:.3f} m heading={s.heading:.1f}'
                f'±{s.heading_sigma:.1f} ({s.heading_source or "-"}) compass='
                f'{s.compass_heading:.1f}{" DISTURBED" if s.compass_disturbed else ""}'
                f' track={s.track_heading:.1f}{hint}')


def main(args=None):
    rclpy.init(args=args)
    node = GnssCompassLocalizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
