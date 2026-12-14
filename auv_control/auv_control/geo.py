"""Angles and a local east/north frame..

Heading convention everywhere in this stack: ENU yaw, radians, measured
counter-clockwise from EAST  mavros publishes IMU orientation in
ENU, so yaw_from_quat() and the LOS bearing use the same convention and no
offsets are needed.
"""
import math

R_EARTH = 6_371_000.0   # mean Earth radius [m]


def wrap(angle):
    """Map any angle to (-pi, pi] — always turn the short way round."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quat(x, y, z, w):
    """ENU yaw from a quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class LocalFrame:

    def __init__(self, lat0_deg, lon0_deg):
        self.lat0_deg, self.lon0_deg = lat0_deg, lon0_deg
        self._lat0 = math.radians(lat0_deg)
        self._lon0 = math.radians(lon0_deg)
        self._coslat0 = math.cos(self._lat0)

    def to_local(self, lat_deg, lon_deg):
        east = R_EARTH * (math.radians(lon_deg) - self._lon0) * self._coslat0
        north = R_EARTH * (math.radians(lat_deg) - self._lat0)
        return east, north

    def to_global(self, east_m, north_m):
        lat = self._lat0 + north_m / R_EARTH
        lon = self._lon0 + east_m / (R_EARTH * self._coslat0)
        return math.degrees(lat), math.degrees(lon)


def point_in_polygon(point, corners):
    """True if point (east, north) is inside the polygon.

    corners is a list of (east, north) going round the shape in order.
    Method: count how many edges a line drawn east from the point crosses.
    An odd count means the point is inside.
    """
    x, y = point
    inside = False
    count = len(corners)
    for i in range(count):
        x1, y1 = corners[i]
        x2, y2 = corners[(i + 1) % count]
        crosses_height = (y1 > y) != (y2 > y)
        if crosses_height:
            x_at_height = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < x_at_height:
                inside = not inside
    return inside


def distance_to_polygon(point, corners):
    """Distance in metres from point to the nearest edge of the polygon."""
    x, y = point
    best = math.inf
    count = len(corners)
    for i in range(count):
        x1, y1 = corners[i]
        x2, y2 = corners[(i + 1) % count]
        dx, dy = x2 - x1, y2 - y1
        length_sq = dx * dx + dy * dy
        if length_sq < 1e-12:
            along = 0.0
        else:
            along = ((x - x1) * dx + (y - y1) * dy) / length_sq
            along = max(0.0, min(1.0, along))      # stay on the edge itself
        nearest_x, nearest_y = x1 + along * dx, y1 + along * dy
        best = min(best, math.hypot(x - nearest_x, y - nearest_y))
    return best
