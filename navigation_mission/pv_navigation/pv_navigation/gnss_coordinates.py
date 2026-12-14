"""Convert the PX4-aligned ROS map coordinates to geographic coordinates."""

from math import asin, atan2, cos, degrees, hypot, pi, radians, sin


EARTH_RADIUS_M = 6_371_000.0
MAX_FIX_AGE_NS = 3_000_000_000


def current_gnss_fix(fix, now_ns, reference_time_us):
    """Check position, fix status, and age against the ROS simulation clock."""
    if fix is None or fix.status.status < 0:
        return False
    stamp = fix.header.stamp
    stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    return (
        stamp_ns > 0
        and stamp_ns >= reference_time_us * 1_000
        and 0 <= now_ns - stamp_ns <= MAX_FIX_AGE_NS
        and -90.0 <= fix.latitude <= 90.0
        and -180.0 <= fix.longitude <= 180.0
    )


def map_to_geographic(origin_latitude, origin_longitude, east, north):
    """Return latitude and longitude in degrees from map east/north metres."""
    distance = hypot(east, north)
    if distance == 0.0:
        return origin_latitude, origin_longitude

    angle = distance / EARTH_RADIUS_M
    if angle >= pi:
        raise ValueError('Der Punkt liegt außerhalb der geografischen Kartenprojektion.')

    reference_lat = radians(origin_latitude)
    sin_ref, cos_ref = sin(reference_lat), cos(reference_lat)
    sin_angle, cos_angle = sin(angle), cos(angle)
    north_fraction = north / distance
    east_fraction = east / distance
    latitude = asin(max(-1.0, min(1.0, cos_angle * sin_ref + north_fraction * sin_angle * cos_ref)))
    longitude_offset = atan2(
        east_fraction * sin_angle,
        cos_angle * cos_ref - north_fraction * sin_angle * sin_ref,
    )
    longitude = (origin_longitude + degrees(longitude_offset) + 180.0) % 360.0 - 180.0
    return degrees(latitude), longitude
