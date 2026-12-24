"""WGS84 latitude/longitude/height <-> local ENU (east, north, up) around a datum. No ROS."""
import math

_A = 6378137.0
_F = 1.0 / 298.257223563
_E2 = _F * (2.0 - _F)


def lla_to_ecef(lat_deg, lon_deg, h_m):
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    n = _A / math.sqrt(1.0 - _E2 * math.sin(lat) ** 2)
    return ((n + h_m) * math.cos(lat) * math.cos(lon),
            (n + h_m) * math.cos(lat) * math.sin(lon),
            (n * (1.0 - _E2) + h_m) * math.sin(lat))


def ecef_to_lla(x, y, z):
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1.0 - _E2))
    for _ in range(6):
        n = _A / math.sqrt(1.0 - _E2 * math.sin(lat) ** 2)
        h = p / math.cos(lat) - n
        lat = math.atan2(z, p * (1.0 - _E2 * n / (n + h)))
    n = _A / math.sqrt(1.0 - _E2 * math.sin(lat) ** 2)
    h = p / math.cos(lat) - n
    return math.degrees(lat), math.degrees(lon), h


class EnuFrame:
    """Local tangent plane at a datum (lat, lon, ellipsoid height)."""

    def __init__(self, lat_deg, lon_deg, h_m):
        self.lat_deg, self.lon_deg, self.h_m = float(lat_deg), float(lon_deg), float(h_m)
        self._origin = lla_to_ecef(lat_deg, lon_deg, h_m)
        lat, lon = math.radians(lat_deg), math.radians(lon_deg)
        sl, cl, so, co = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
        self._e = (-so, co, 0.0)
        self._n = (-sl * co, -sl * so, cl)
        self._u = (cl * co, cl * so, sl)

    def to_enu(self, lat_deg, lon_deg, h_m):
        x, y, z = lla_to_ecef(lat_deg, lon_deg, h_m)
        d = (x - self._origin[0], y - self._origin[1], z - self._origin[2])
        return tuple(sum(a * b for a, b in zip(axis, d)) for axis in (self._e, self._n, self._u))

    def to_lla(self, e, n, u):
        x, y, z = (self._origin[i] + e * self._e[i] + n * self._n[i] + u * self._u[i]
                   for i in range(3))
        return ecef_to_lla(x, y, z)
