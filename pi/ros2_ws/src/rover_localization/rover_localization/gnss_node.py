"""ZED-F9P over USB serial (UBX NAV-PVT) with an optional built-in NTRIP client. No sudo needed.

An alternative to rover_gnss (ublox_dgnss), which needs an apt install and a udev rule.
The receiver configuration is left as it is (NAV-PVT on USB, 1 Hz at the time of writing).

Publishes
  fix          sensor_msgs/NavSatFix        status: -1 none, 0 single, 2 RTK float/fixed;
                                            covariance diagonal h_acc^2, h_acc^2, v_acc^2
  gnss/status  rover_interfaces/GnssStatus  RTK state, satellites, accuracy, correction age

NTRIP: with ntrip:=true the caster in ntrip_params_file (the same file format as
rover_gnss/config/ntrip.example.yaml: host, port, mountpoint, username, password) is read and the
RTCM stream is written to the receiver. It reconnects after errors or maxage_conn s of silence.
"""
import base64
import math
import os
import socket
import threading
import time

import rclpy
import serial
import yaml
from rclpy.node import Node
from rover_interfaces.msg import GnssStatus
from sensor_msgs.msg import NavSatFix, NavSatStatus

from . import ubx

NAVSAT_STATUS = {'none': NavSatStatus.STATUS_NO_FIX, 'single': NavSatStatus.STATUS_FIX,
                 'float': NavSatStatus.STATUS_GBAS_FIX, 'fixed': NavSatStatus.STATUS_GBAS_FIX}
SERVICES = (NavSatStatus.SERVICE_GPS | NavSatStatus.SERVICE_GLONASS
            | NavSatStatus.SERVICE_COMPASS | NavSatStatus.SERVICE_GALILEO)


def load_ntrip(path):
    with open(os.path.expanduser(path)) as f:
        data = yaml.safe_load(f)
    params = data.get('/**', data).get('ros__parameters', data)
    return {
        'host': str(params['host']), 'port': int(params.get('port', 2101)),
        'mountpoint': str(params['mountpoint']).lstrip('/'),
        'username': str(params.get('username') or ''), 'password': str(params.get('password') or ''),
        'maxage_conn': float(params.get('maxage_conn', 30)),
    }


class F9pGnssNode(Node):
    def __init__(self):
        super().__init__('f9p_gnss')
        p = self.declare_parameter
        self._port = p('port', '/dev/ttyACM0').value
        self._baud = p('baud', 115200).value
        self._frame_id = p('frame_id', 'gnss_antenna').value
        self._epoch_clock = ubx.EpochClock(p('min_latency_s', 0.08).value)
        use_ntrip = p('ntrip', False).value
        ntrip_file = p('ntrip_params_file', '~/.config/pixeldepth-rover/ntrip.yaml').value

        self._pub_fix = self.create_publisher(NavSatFix, 'fix', 10)
        self._pub_status = self.create_publisher(GnssStatus, 'gnss/status', 10)
        self._ser = serial.Serial(self._port, self._baud, timeout=0.2)
        self._write_lock = threading.Lock()
        self._rtcm_bytes = 0
        self._rtcm_last = None
        self._stop = threading.Event()
        self._last_log = 0.0
        threading.Thread(target=self._read_loop, daemon=True).start()
        if use_ntrip:
            cfg = load_ntrip(ntrip_file)
            self.get_logger().info(f'NTRIP {cfg["host"]}:{cfg["port"]}/{cfg["mountpoint"]}')
            threading.Thread(target=self._ntrip_loop, args=(cfg,), daemon=True).start()
        self.get_logger().info(f'reading {self._port}')

    # ---- receiver ----
    def _read_loop(self):
        reader = ubx.UbxReader()
        while not self._stop.is_set() and rclpy.ok():
            try:
                data = self._ser.read(4096)
            except serial.SerialException as e:
                self.get_logger().error(f'serial: {e}')
                time.sleep(1.0)
                continue
            if not data:
                continue
            rx = self.get_clock().now().nanoseconds
            for cls, mid, payload in reader.feed(data):
                if (cls, mid) == ubx.NAV_PVT:
                    try:
                        self._publish(ubx.parse_nav_pvt(payload), rx)
                    except ValueError as e:
                        self.get_logger().warning(str(e))

    def _publish(self, pvt, rx_ns):
        stamp_ns = int(self._epoch_clock.stamp(pvt.itow_ms, rx_ns * 1e-9) * 1e9)
        stamp = rclpy.time.Time(nanoseconds=stamp_ns).to_msg()
        fix = NavSatFix()
        fix.header.stamp, fix.header.frame_id = stamp, self._frame_id
        fix.status.status = NAVSAT_STATUS[pvt.rtk]
        fix.status.service = SERVICES
        fix.latitude, fix.longitude, fix.altitude = pvt.lat_deg, pvt.lon_deg, pvt.height_m
        h2, v2 = pvt.h_acc_m ** 2, pvt.v_acc_m ** 2
        fix.position_covariance = [h2, 0.0, 0.0, 0.0, h2, 0.0, 0.0, 0.0, v2]
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self._pub_fix.publish(fix)

        st = GnssStatus()
        st.header = fix.header
        st.rtk, st.fix_type, st.num_sv = pvt.rtk, pvt.fix_type, pvt.num_sv
        st.lat_deg, st.lon_deg, st.height_m, st.h_msl_m = (
            pvt.lat_deg, pvt.lon_deg, pvt.height_m, pvt.h_msl_m)
        st.h_acc_m, st.v_acc_m = pvt.h_acc_m, pvt.v_acc_m
        st.ground_speed_mps, st.heading_motion_deg = pvt.ground_speed_mps, pvt.heading_motion_deg
        st.rtcm_age_s = math.nan if self._rtcm_last is None else time.monotonic() - self._rtcm_last
        st.rtcm_bytes = self._rtcm_bytes
        st.itow_ms = pvt.itow_ms
        self._pub_status.publish(st)
        now = time.monotonic()
        if now - self._last_log >= 10.0:
            self._last_log = now
            self.get_logger().info(
                f'{pvt.rtk} sv={pvt.num_sv} hAcc={pvt.h_acc_m:.3f} m '
                f'rtcm={self._rtcm_bytes} B (age {st.rtcm_age_s:.1f} s)')

    # ---- NTRIP ----
    def _ntrip_loop(self, cfg):
        backoff = 1.0
        while not self._stop.is_set() and rclpy.ok():
            try:
                self._ntrip_session(cfg)
                backoff = 1.0
            except (OSError, RuntimeError) as e:
                self.get_logger().warning(f'NTRIP: {e}; retry in {backoff:.0f} s')
            self._stop.wait(backoff)
            backoff = min(backoff * 2, 30.0)

    def _ntrip_session(self, cfg):
        req = (f'GET /{cfg["mountpoint"]} HTTP/1.0\r\nUser-Agent: NTRIP rover_localization/0.1\r\n'
               f'Accept: */*\r\n')
        if cfg['username']:
            token = base64.b64encode(f'{cfg["username"]}:{cfg["password"]}'.encode()).decode()
            req += f'Authorization: Basic {token}\r\n'
        req += '\r\n'
        with socket.create_connection((cfg['host'], cfg['port']), timeout=10) as s:
            s.settimeout(cfg['maxage_conn'])
            s.sendall(req.encode())
            head = b''
            while b'\r\n' not in head:
                chunk = s.recv(1024)
                if not chunk:
                    raise RuntimeError('caster closed the connection')
                head += chunk
            line, _, rest = head.partition(b'\r\n')
            if b'200' not in line:
                raise RuntimeError(f'caster answered {line[:80]!r}')
            if b'\r\n\r\n' in head:          # HTTP/1.1-style header block: skip it
                rest = head.split(b'\r\n\r\n', 1)[1]
            self.get_logger().info(f'NTRIP connected: {line.decode(errors="replace")}')
            if rest:
                self._write_rtcm(rest)
            while not self._stop.is_set():
                data = s.recv(4096)
                if not data:
                    raise RuntimeError('caster closed the connection')
                self._write_rtcm(data)

    def _write_rtcm(self, data):
        with self._write_lock:
            self._ser.write(data)
        self._rtcm_bytes += len(data)
        self._rtcm_last = time.monotonic()

    def destroy_node(self):
        self._stop.set()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = F9pGnssNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
