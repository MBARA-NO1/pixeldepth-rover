"""geo_mapper: GNSS track map (PHONE_PI_INTERFACE.md 7). For now the RTK track only; phone
obstacles and markers will be added to the same map directory later.

Subscribes
  gnss/status   rover_interfaces/GnssStatus  one row per GNSS solution (antenna position)
Publishes
  map/status    std_msgs/String  JSON summary (recording, dir, points, length, ...), 1 Hz, latched
Services
  map/start     std_srvs/Trigger  start a new recording in <output_dir>/<YYYYmmdd_HHMMSS>/
  map/stop      std_srvs/Trigger  stop and write the final files
Files: see track_map.py. GeoJSON and info.json are rewritten every save_period_s and at stop.
"""
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rover_interfaces.msg import GnssStatus
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .track_map import TrackRecorder


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class GeoMapper(Node):
    def __init__(self):
        super().__init__('geo_mapper')
        p = self.declare_parameter
        self._rec = TrackRecorder(
            output_dir=p('output_dir', '~/maps').value,
            min_step_m=p('min_step_m', 0.05).value,
            max_hacc_m=p('max_hacc_m', 1.0).value,
            gap_s=p('gap_s', 3.0).value)
        save_period = p('save_period_s', 5.0).value
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self.create_publisher(String, 'map/status', latched)
        self.create_subscription(GnssStatus, 'gnss/status', self._on_gnss, 10)
        self.create_service(Trigger, 'map/start', self._srv_start)
        self.create_service(Trigger, 'map/stop', self._srv_stop)
        self.create_timer(save_period, self._save)
        self.create_timer(1.0, self._publish)
        if p('autostart', False).value:
            self._start()
        self._publish()

    def _on_gnss(self, m):
        t = stamp_s(m.header.stamp) or time.time()
        self._rec.add(t, m.lat_deg, m.lon_deg, m.height_m, m.rtk, m.h_acc_m,
                      fix_type=m.fix_type, num_sv=m.num_sv, h_msl=m.h_msl_m, v_acc=m.v_acc_m,
                      speed=m.ground_speed_mps, course=m.heading_motion_deg,
                      rtcm_age=m.rtcm_age_s)

    def _start(self):
        path = self._rec.start(time.time())
        self.get_logger().info(f'recording track to {path}')
        return path

    def _srv_start(self, req, res):
        try:
            res.message = self._start()
            res.success = True
        except OSError as e:
            res.success, res.message = False, str(e)
            self.get_logger().error(f'cannot start: {e}')
        self._publish()
        return res

    def _srv_stop(self, req, res):
        path = self._rec.stop(time.time())
        res.success, res.message = path is not None, path or 'not recording'
        if path:
            s = self._rec.summary()
            self.get_logger().info(f'saved {path}: {s["points"]} points, {s["length_m"]} m, '
                                   f'fixed {s["counts"]["fixed"]} float {s["counts"]["float"]} '
                                   f'other {s["counts"]["other"]}')
        self._publish()
        return res

    def _save(self):
        if self._rec.recording:
            try:
                self._rec.save()
            except OSError as e:
                self.get_logger().error(f'save failed: {e}')

    def _publish(self):
        self._pub.publish(String(data=json.dumps(self._rec.summary())))

    def shutdown(self):
        if self._rec.recording:
            path = self._rec.stop(time.time())
            self.get_logger().info(f'saved {path}')


def main(args=None):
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
