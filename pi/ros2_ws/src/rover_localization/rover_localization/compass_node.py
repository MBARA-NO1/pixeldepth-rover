"""WitMotion IMU on USB serial -> calibrated, tilt-compensated true heading of the rover.

Publishes compass/reading (rover_interfaces/CompassReading) for every magnetometer packet,
using the latest angle packet for roll and pitch.

Parameters
  calibration_file  JSON from ~/compass_calib/fit_mag.py (offset, matrix, radius_mean)
  declination_deg   magnetic declination, east positive (about -8.4 at Tottori)
  mount_yaw_deg     rover forward relative to the sensor X axis; find it by comparing
                    with the RTK track (localizer logs witmotion - trajectory)
  field_tolerance   |m| / radius_mean outside 1 +- this: disturbed
  dip_ref_deg, dip_tolerance_deg   inclination check (NaN = off)
"""
import math
import os
import time

import rclpy
import serial
from rclpy.duration import Duration
from rclpy.node import Node
from rover_interfaces.msg import CompassReading

from . import witmotion


class WitMotionCompassNode(Node):
    def __init__(self):
        super().__init__('witmotion_compass')
        p = self.declare_parameter
        port = p('port', '/dev/ttyUSB0').value
        baud = p('baud', 9600).value
        self._latency = Duration(seconds=p('latency_s', 0.05).value)
        self._frame_id = p('frame_id', 'compass').value
        cal_file = os.path.expanduser(
            p('calibration_file', '~/compass_calib/mag_calib_20261210.json').value)
        self._decl = p('declination_deg', -8.4).value
        self._mount = p('mount_yaw_deg', 0.0).value
        self._field_tol = p('field_tolerance', 0.15).value
        self._dip_ref = p('dip_ref_deg', 43.0).value
        self._dip_tol = p('dip_tolerance_deg', 10.0).value

        self._cal = witmotion.MagCalibration.load(cal_file)
        self.get_logger().info(f'calibration {cal_file} (|m| reference {self._cal.radius:.0f})')
        self._pub = self.create_publisher(CompassReading, 'compass/reading', 10)
        self._ser = serial.Serial(port, baud, timeout=0.1)
        self._reader = witmotion.WitReader()
        self._angles = None
        self._last_log = 0.0
        self.create_timer(0.02, self._poll)

    def _poll(self):
        data = self._ser.read(self._ser.in_waiting or 1)
        for kind, raw in self._reader.feed(data):
            if kind == witmotion.ANGLE:
                self._angles = witmotion.angles_deg(raw)
            elif kind == witmotion.MAG and self._angles is not None:
                self._publish(raw)

    def _publish(self, raw):
        roll, pitch, _yaw = self._angles
        mag_hdg, norm, dip = witmotion.heading(self._cal.apply(raw), roll, pitch)
        msg = CompassReading()
        msg.header.stamp = (self.get_clock().now() - self._latency).to_msg()
        msg.header.frame_id = self._frame_id
        msg.magnetic_heading_deg = mag_hdg
        msg.declination_deg = self._decl
        msg.mount_yaw_deg = self._mount
        msg.true_heading_deg = (mag_hdg + self._decl + self._mount) % 360.0
        msg.roll_deg, msg.pitch_deg = roll, pitch
        msg.field_norm = norm
        msg.field_ratio = norm / self._cal.radius if self._cal.radius > 0 else math.nan
        msg.dip_deg = dip
        bad_field = math.isfinite(msg.field_ratio) and abs(msg.field_ratio - 1) > self._field_tol
        bad_dip = math.isfinite(self._dip_ref) and abs(dip - self._dip_ref) > self._dip_tol
        msg.disturbed = bool(bad_field or bad_dip)
        self._pub.publish(msg)
        now = time.monotonic()
        if now - self._last_log >= 10.0:
            self._last_log = now
            self.get_logger().info(
                f'true {msg.true_heading_deg:.1f} (mag {mag_hdg:.1f}) |m| ratio '
                f'{msg.field_ratio:.2f} dip {dip:.0f} roll {roll:.1f} pitch {pitch:.1f}'
                + (' DISTURBED' if msg.disturbed else ''))


def main(args=None):
    rclpy.init(args=args)
    node = WitMotionCompassNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
