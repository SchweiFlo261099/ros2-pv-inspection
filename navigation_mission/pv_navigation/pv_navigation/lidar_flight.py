"""Read the three Gazebo LiDAR streams in the navigation map frame."""

from collections import deque
from dataclasses import dataclass
from functools import lru_cache
from math import cos, hypot, isfinite, isinf, pi, sin, sqrt
from struct import Struct

from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformException, TransformListener


MAX_SAMPLE_AGE_S = 0.65
CORRIDOR_RADIUS_M = 0.65
FRONT_LOOKAHEAD_M = 2.5
# Match models/x500_pv/model.sdf. Odd dimensions put a ray on the sensor axis.
DOWN_SCAN_DIMENSIONS = (65, 49)
DOWN_RANGE_M = (0.10, 20.0)
# Slightly beyond half the 2.30/2.35 m row pitch, including scan spacing.
PANEL_RADIUS_M = 1.65
PANEL_BAND_M = 0.08
SCAN_GEOMETRY = {
    (360, 16): (pi, pi / 12, 0.20),
    (33, 25): (pi / 3, pi / 3, 0.15),
}


@dataclass(frozen=True)
class Cloud:
    """Projected obstacle returns in the map frame with the original sensor timestamp."""
    stamp: float
    points: tuple


@dataclass(frozen=True)
class Surface:
    """Distinguish the upper panel surface from the centre ray used to detect roof edges."""
    stamp: float
    up: float
    center_up: float


def stamp_seconds(message):
    """Convert the ROS header time to seconds on the simulation clock."""
    stamp = message.header.stamp
    return stamp.sec + stamp.nanosec * 1e-9


def rotation_rows(q):
    """Return a normalized quaternion's rotation matrix."""
    norm = sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if not isfinite(norm) or norm < 1e-6:
        raise ValueError('Ungültige LiDAR-Rotation.')
    x, y, z, w = q.x / norm, q.y / norm, q.z / norm, q.w / norm
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


@lru_cache(maxsize=2)
def ray_directions(width, height):
    """Return the dominant axes needed to interpret Gazebo's signed infinities."""
    yaw_span, pitch_span, minimum = SCAN_GEOMETRY[(width, height)]
    yaw = [2 * yaw_span * i / (width - 1) - yaw_span for i in range(width)]
    pitch = [2 * pitch_span * i / (height - 1) - pitch_span for i in range(height)]
    rays = []
    for angle_v in pitch:
        for angle_h in yaw:
            direction = (cos(angle_v) * cos(angle_h), cos(angle_v) * sin(angle_h), sin(angle_v))
            axis = max(range(3), key=lambda index: abs(direction[index]))
            rays.append((axis, direction[axis], tuple(value * minimum for value in direction)))
    return rays


def xyz_reader(message):
    """Return a reader for a validated XYZ layout, including row padding."""
    fields = {field.name: field for field in message.fields}
    coords = tuple(fields.get(axis) for axis in ('x', 'y', 'z'))
    if any(field is None or field.datatype != PointField.FLOAT32 for field in coords):
        raise ValueError('LiDAR-Punktwolke enthält keine XYZ-Float32-Felder.')
    offsets = tuple(field.offset for field in coords)
    if (
        min(offsets) < 0 or max(offsets) + 4 > message.point_step
        or message.row_step < message.width * message.point_step
        or len(message.data) < message.row_step * message.height
    ):
        raise ValueError('LiDAR-Punktwolke ist unvollständig.')
    unpack = Struct('>f' if message.is_bigendian else '<f').unpack_from
    data = memoryview(message.data)
    def read(row, col):
        """Use the recorded row stride so padding never becomes an extra point."""
        start = row * message.row_step + col * message.point_step
        return tuple(unpack(data, start + offset)[0] for offset in offsets)

    return read


def xyz_points(message):
    """Read the usable rays in an organized obstacle scan."""
    read = xyz_reader(message)
    dimensions = (message.width, message.height)
    rays = ray_directions(*dimensions) if dimensions in SCAN_GEOMETRY else None
    valid_scan = False
    for row in range(message.height):
        for col in range(message.width):
            x, y, z = read(row, col)
            if isfinite(x) and isfinite(y) and isfinite(z):
                valid_scan = True
                yield x, y, z
            elif rays is not None:
                axis, sign, near_point = rays[row * message.width + col]
                value = (x, y, z)[axis]
                if isinf(value):
                    valid_scan = True
                    if value * sign < 0:
                        # Gazebo encodes a hit closer than min_range as negative depth.
                        yield near_point
    if not valid_scan:
        raise ValueError('LiDAR-Punktwolke enthält keine verwertbaren Strahlen.')


def project_cloud(message, transform):
    """Transform each valid XYZ return into the map frame at acquisition time."""
    row_e, row_n, row_u = rotation_rows(transform.rotation)
    p = transform.translation
    if not all(isfinite(value) for value in (p.x, p.y, p.z)):
        raise ValueError('Ungültige LiDAR-Position.')
    return Cloud(stamp_seconds(message), tuple(
        (
            p.x + row_e[0] * x + row_e[1] * y + row_e[2] * z,
            p.y + row_n[0] * x + row_n[1] * y + row_n[2] * z,
            p.z + row_u[0] * x + row_u[1] * y + row_u[2] * z,
        )
        for x, y, z in xyz_points(message)
    ))


def project_surface(message, transform):
    """Keep the centre for edge detection and track the local upper surface."""
    row_up = rotation_rows(transform.rotation)[2]
    sensor_up = transform.translation.z
    if (message.width, message.height) != DOWN_SCAN_DIMENSIONS:
        return None
    if row_up[0] > -0.85 or not isfinite(sensor_up):
        return None

    read = xyz_reader(message)

    def elevation(dr, dc):
        """Return the map height for a ray offset from the scan centre, or None for invalid data."""
        x, y, z = read(message.height // 2 + dr, message.width // 2 + dc)
        if not DOWN_RANGE_M[0] <= x <= DOWN_RANGE_M[1] or not (isfinite(y) and isfinite(z)):
            return None
        return sensor_up + row_up[0] * x + row_up[1] * y + row_up[2] * z

    up = elevation(0, 0)
    if up is None:
        # Only bridge a missing centre ray on a locally consistent surface.
        # Never average a valid centre hit with returns across the roof edge.
        neighbours = [elevation(*offset) for offset in ((-1, 0), (1, 0), (0, -1), (0, 1))]
        if None in neighbours or max(neighbours) - min(neighbours) > 0.15:
            return None
        up = sum(neighbours) / 4

    # Use horizontal distance in map coordinates, independent of sensor tilt.
    # One or two stray side returns must not lift the setpoint.
    higher = []
    a, b, c = row_up
    for row in range(message.height):
        for col in range(message.width):
            x, y, z = read(row, col)
            if not DOWN_RANGE_M[0] <= x <= DOWN_RANGE_M[1] or not (isfinite(y) and isfinite(z)):
                continue
            # Gazebo x500_pv: fixed near returns at both outer edges of the scan.
            # Mask only those side rays for panel estimation, never the centre.
            if (col < 6 or col >= message.width - 6) and x < 0.18:
                continue
            dz = a * x + b * y + c * z
            if dz >= 0.0 or sensor_up + dz <= up:
                continue
            if x*x + y*y + z*z - dz*dz <= PANEL_RADIUS_M**2:
                higher.append(sensor_up + dz)

    higher.sort(reverse=True)
    for i in range(len(higher) - 2):
        if higher[i] - higher[i + 2] <= PANEL_BAND_M:
            return Surface(stamp_seconds(message), higher[i + 2], up)
    return Surface(stamp_seconds(message), up, up)


def forward_blocked(cloud, pose, goal):
    """Check a short horizontal corridor between the vehicle and its next target."""
    east, north, up = pose
    delta_n, delta_e = goal[0] - north, goal[1] - east
    length = hypot(delta_e, delta_n)
    if length <= 0.15:
        return False
    ahead_e, ahead_n = delta_e / length, delta_n / length
    limit = min(FRONT_LOOKAHEAD_M, length + CORRIDOR_RADIUS_M)
    for x, y, z in cloud.points:
        if abs(z - up) > 0.55:
            continue
        de, dn = x - east, y - north
        if (
            0.15 < de * ahead_e + dn * ahead_n <= limit
            and abs(de * ahead_n - dn * ahead_e) <= CORRIDOR_RADIUS_M
        ):
            return True
    return False


def ceiling_blocked(cloud, pose, wanted_rise):
    """Check the sampled vertical corridor including space to stop."""
    east, north, up = pose
    return any(
        0.20 < z - up < wanted_rise + 0.65
        and hypot(x - east, y - north) <= CORRIDOR_RADIUS_M
        for x, y, z in cloud.points
    )


class LidarInputs:
    """Keep recent messages until TF is available at their measurement stamp."""

    def __init__(self, node):
        self.tf = Buffer(node=node)
        self.listener = TransformListener(self.tf, node)
        self.messages = [deque(maxlen=4) for _ in range(3)]
        self.cache = [None] * 3
        self.last_processed_stamp = [0.0] * 3
        # Python 3.12 does not expose a callback signature for deque.append.
        self.subscriptions = [
            node.create_subscription(PointCloud2, '/pv/lidar/points',
                                     lambda msg: self.messages[0].append(msg), qos_profile_sensor_data),
            node.create_subscription(PointCloud2, '/pv/lidar/up/points',
                                     lambda msg: self.messages[1].append(msg), qos_profile_sensor_data),
            node.create_subscription(PointCloud2, '/pv/lidar/down/points',
                                     lambda msg: self.messages[2].append(msg), qos_profile_sensor_data),
        ]

    def clear(self):
        """Discard cached sensor data when the reference frame changes."""
        for queue in self.messages:
            queue.clear()
        self.cache = [None] * 3
        self.last_processed_stamp = [0.0] * 3

    def snapshot(self, now):
        """Read side, ceiling and downward measurements in a fixed order for one control step."""
        for index, (frame, dimensions) in enumerate((
            ('lidar_link', (360, 16)), ('lidar_up_link', (33, 25)), ('lidar_down_link', DOWN_SCAN_DIMENSIONS),
        )):
            self.update(index, frame, dimensions, now)
        return tuple(self.cache)

    def update(self, index, frame, dimensions, now):
        """Project only fresh scans with the correct frame and dimensions."""
        cached = self.cache[index]
        if cached is not None and not 0.0 <= now - cached.stamp <= MAX_SAMPLE_AGE_S:
            self.cache[index] = None
        for message in reversed(self.messages[index]):
            stamp = stamp_seconds(message)
            if not 0.0 <= now - stamp <= MAX_SAMPLE_AGE_S or stamp <= self.last_processed_stamp[index]:
                continue
            if message.header.frame_id != frame or (
                (message.width, message.height) != dimensions
            ):
                self.cache[index] = None
                self.last_processed_stamp[index] = stamp
                break
            try:
                transform = self.tf.lookup_transform(
                    'map', frame, Time.from_msg(message.header.stamp)
                ).transform
            except TransformException:
                continue
            try:
                self.cache[index] = (
                    project_surface(message, transform) if frame == 'lidar_down_link' else project_cloud(message, transform)
                )
            except ValueError:
                self.cache[index] = None
            self.last_processed_stamp[index] = stamp
            break
