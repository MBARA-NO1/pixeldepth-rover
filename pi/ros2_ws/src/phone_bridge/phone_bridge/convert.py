"""Phone observations in the shape of the spec's examples (PHONE_PI_INTERFACE.md section 4) ->
the ROS 2 messages the phone publishes.

Since v0.8 the phone builds these messages itself (PiLink.kt); this is the same conversion in
Python, used by dummy_phone. Keep the two in step.
"""
import json

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, Pose, PoseStamped
from phone_interfaces.msg import (CompassHeading, GroundEstimate, Marker, MarkerArray, Obstacle,
                                  ObstacleArray, PhoneHello, PhoneStamp)

from .protocol import int_or, local_to_ros, num, phone_yaw_to_ros_rad, yaw_to_quaternion


def ns_to_time(ns):
    return Time(sec=int(ns // 1_000_000_000), nanosec=int(ns % 1_000_000_000))


def phone_stamp(msg, time_synced):
    return PhoneStamp(
        map_epoch=int(msg['map_epoch']),
        seq=int(msg['seq']),
        phone_mono_ns=int(msg['t_mono_ns']),
        phone_unix_ms=int(msg['t_unix_ms']),
        time_synced=bool(time_synced),
    )


def _point(x_m, forward_m, z_m=0.0):
    x, y, z = local_to_ros(x_m, forward_m, z_m)
    return Point(x=x, y=y, z=z)


def camera_pose(cam, z_m=0.0):
    """{"x_m", "forward_m", "yaw_deg"} -> Pose in phone_map (yaw only)."""
    pose = Pose(position=_point(cam['x_m'], cam['forward_m'], z_m))
    qx, qy, qz, qw = yaw_to_quaternion(phone_yaw_to_ros_rad(cam['yaw_deg']))
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = qx, qy, qz, qw
    return pose


def hello_msg(msg, header, stamp):
    cfg = msg.get('config') or {}
    return PhoneHello(
        header=header,
        phone=stamp,
        device=str(msg.get('device') or ''),
        app_version=str(msg.get('app_version') or ''),
        mount_height_m=num(cfg.get('mount_height_m')),
        map_cell_m=num(cfg.get('map_cell_m')),
        aruco_dictionary=str(cfg.get('aruco_dictionary') or ''),
        aruco_side_m=num(cfg.get('aruco_side_m')),
        max_mapping_range_m=num(cfg.get('max_mapping_range_m')),
        config_json=json.dumps(cfg, ensure_ascii=False),
    )


def pose_msg(msg, header):
    """pose -> PoseStamped, or None when not tracking (local is null)."""
    local = msg.get('local')
    if not msg.get('tracking') or local is None:
        return None
    out = PoseStamped(header=header)
    out.pose = camera_pose(local, num(local.get('height_m'), 0.0))
    return out


def compass_msg(msg, header, stamp):
    """pose.compass -> CompassHeading, or None when the phone has no compass."""
    c = msg.get('compass')
    if c is None:
        return None
    local = msg.get('local')
    tracking = bool(msg.get('tracking')) and local is not None
    return CompassHeading(
        header=header,
        phone=stamp,
        true_heading_deg=num(c.get('true_heading_deg')),
        magnetic_heading_deg=num(c.get('magnetic_heading_deg')),
        declination_deg=num(c.get('declination_deg')),
        accuracy_deg=num(c.get('accuracy_deg')),
        status=int_or(c.get('status')),
        pitch_deg=num(c.get('pitch_deg')),
        tracking=tracking,
        vio_yaw_deg=num(local.get('yaw_deg')) if tracking else float('nan'),
    )


def ground_msg(msg, header, stamp):
    g = msg.get('ground')
    if g is None:
        return None
    return GroundEstimate(
        header=header,
        phone=stamp,
        fit_valid=bool(g.get('fit_valid')),
        camera_height_m=num(g.get('camera_height_m')),
        slope_deg=num(g.get('slope_deg')),
        fit_age_ms=int_or(g.get('fit_age_ms')),
        source=str(g.get('source') or ''),
    )


def obstacles_msg(msg, header, stamp):
    out = ObstacleArray(header=header, phone=stamp, camera=camera_pose(msg['camera']))
    for it in msg['items']:
        out.obstacles.append(Obstacle(
            position=_point(it['x_m'], it['forward_m']),
            length_m=num(it.get('length_m')),
            width_m=num(it.get('width_m')),
            height_m=num(it.get('height_m')),
            cells=int_or(it.get('cells')),
            distance_m=num(it.get('distance_m')),
            bearing_deg=num(it.get('bearing_deg')),
        ))
    return out


def markers_msg(msg, header, stamp):
    out = MarkerArray(header=header, phone=stamp, camera=camera_pose(msg['camera']))
    for it in msg['items']:
        out.markers.append(Marker(
            id=int(it['id']),
            position=_point(it['x_m'], it['forward_m'], num(it.get('height_m'), 0.0)),
            observations=int_or(it.get('observations')),
            spread_m=num(it.get('spread_m')),
            last_seen_ago_ms=int_or(it.get('last_seen_ago_ms')),
        ))
    return out
