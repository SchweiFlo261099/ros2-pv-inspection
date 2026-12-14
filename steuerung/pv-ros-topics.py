#!/usr/bin/env python3
"""Show either navigation or sensor telemetry in one refreshable ROS terminal."""

import argparse
from math import hypot, isfinite
import sys
from time import monotonic, strftime

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from nav_msgs.msg import Odometry, Path
import numpy as np
from px4_msgs.msg import VehicleStatus
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, NavSatFix, PointCloud2, PointField


INTERVAL = 3.0
SOFT_TIMEOUT = 2 * INTERVAL

ODOMETRY = '/pv/drone/odometry'
STATUS = '/fmu/out/vehicle_status_v1'
GNSS = '/pv/gnss/fix'
ROUTE = '/pv/navigation/survey_path'
PREVIEW = '/pv/navigation/flight_preview'

RGB = '/pv/camera/rgb/image_raw'
RGB_INFO = '/pv/camera/rgb/camera_info'
THERMAL = '/pv/camera/thermal/image_raw'
THERMAL_INFO = '/pv/camera/thermal/camera_info'
LIDAR = '/pv/lidar/points'
LIDAR_DOWN = '/pv/lidar/down/points'
DIAGNOSTICS = '/diagnostics'


def show(title, lines):
    """Refresh the terminal in place so the current telemetry remains visible."""
    screen = [f'{title} · {strftime("%H:%M:%S")} · alle 3 s', '', *lines]
    if sys.stdout.isatty():
        sys.stdout.write('\033[H\033[2J')
    print('\n'.join(screen), flush=True)


def topic_rows(node, topics):
    """Report ROS graph endpoints independently of incoming sensor values."""
    rows = ['', ' P  S  Topic  (P = Sender, S = Empfänger, ohne diese Anzeige)']
    for topic in topics:
        publishers = node.get_publishers_info_by_topic(topic)
        subscribers = node.get_subscriptions_info_by_topic(topic)
        receivers = sum(
            (entry.node_name, entry.node_namespace) != (node.get_name(), node.get_namespace())
            for entry in subscribers
        )
        rows.append(f'{len(publishers):2} {receivers:2}  {topic}')
    return rows


class NavigationMonitor(Node):
    """Summarise vehicle state, position and planned flight data for window 10."""
    def __init__(self):
        super().__init__('pv_topic_monitor', enable_rosout=False, start_parameter_services=False)
        self.samples = {}
        for msg_type, topic in ((Odometry, ODOMETRY), (VehicleStatus, STATUS), (NavSatFix, GNSS)):
            self.create_subscription(
                msg_type, topic, lambda msg, topic=topic: self.record(topic, msg),
                qos_profile_sensor_data,
            )
        self.path_sizes = {}
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic in (ROUTE, PREVIEW):
            self.create_subscription(
                Path, topic, lambda msg, topic=topic: self.record_path(topic, msg), retained,
            )
        self.render()
        self.create_timer(INTERVAL, self.render)

    def record(self, topic, message):
        """Cache the newest sample for the next terminal refresh."""
        self.samples[topic] = (monotonic(), message)

    def record_path(self, topic, message):
        """Record the current route, including the empty path used to clear it."""
        self.path_sizes[topic] = len(message.poses)

    def recent(self, topic, now):
        """Check freshness before displaying the last known value."""
        received, msg = self.samples.get(topic, (0.0, None))
        return msg if now - received <= SOFT_TIMEOUT else None

    def render(self):
        """Combine the latest observations into one terminal view."""
        now = monotonic()
        odom = self.recent(ODOMETRY, now)
        position = 'warte auf aktuelle Odometrie'
        if odom is not None:
            p = odom.pose.pose.position
            v = odom.twist.twist.linear
            position = f'x {p.x:.2f} · y {p.y:.2f} · z {p.z:.2f} m · {hypot(v.x, v.y, v.z):.2f} m/s'
        status = self.recent(STATUS, now)
        px4 = 'warte auf PX4-Status'
        if status is not None:
            modes = {
                VehicleStatus.NAVIGATION_STATE_AUTO_TAKEOFF: 'Takeoff',
                VehicleStatus.NAVIGATION_STATE_AUTO_LOITER: 'Hold',
                VehicleStatus.NAVIGATION_STATE_OFFBOARD: 'Offboard',
                VehicleStatus.NAVIGATION_STATE_AUTO_LAND: 'Land',
            }
            arming = 'Armed' if status.arming_state == VehicleStatus.ARMING_STATE_ARMED else 'Disarmed'
            mode = modes.get(status.nav_state, f'Modus {status.nav_state}')
            px4 = f'{arming} · {mode}' + (' · Failsafe aktiv' if status.failsafe else '')
        fix = self.recent(GNSS, now)
        gnss = 'warte auf gültigen Fix'
        if fix is not None and fix.status.status >= 0:
            if isfinite(fix.latitude) and isfinite(fix.longitude):
                gnss = f'{fix.latitude:.6f}°, {fix.longitude:.6f}°'
        lines = [
            f'Position map   {position}',
            f'PX4            {px4}',
            f'GNSS           {gnss}',
            f'Routenpunkte   geplant {self.path_sizes.get(ROUTE, "–")} · Vorschau {self.path_sizes.get(PREVIEW, "–")}',
        ]
        lines.extend(topic_rows(self, (
            ODOMETRY, STATUS, GNSS, ROUTE, PREVIEW,
            '/pv/navigation/survey_preview',
            '/fmu/in/vehicle_command', '/fmu/in/offboard_control_mode', '/fmu/in/trajectory_setpoint',
        )))
        show('Navigation · Live-Topics', lines)


def rgb_summary(msg):
    """Summarise the RGB frame without copying the complete image into the terminal."""
    base = f'{msg.width} × {msg.height} · {msg.encoding}'
    if msg.encoding not in ('rgb8', 'bgr8') or not (msg.width and msg.height):
        return base
    offset = (msg.height // 2) * msg.step + (msg.width // 2) * 3
    channels = tuple(msg.data[offset:offset + 3])
    if len(channels) != 3:
        return base
    rgb = channels if msg.encoding == 'rgb8' else channels[::-1]
    return f'{base} · Bildmitte RGB {rgb}'


def camera_info_summary(msg):
    """Display the camera calibration metadata received alongside the image."""
    return f'{msg.width} × {msg.height} · fx {msg.k[0]:.1f} · fy {msg.k[4]:.1f} px'


def thermal_summary(msg):
    """Summarise usable temperature samples from the thermal stream."""
    if msg.encoding != '32FC1':
        return f'{msg.encoding} · erwartet 32FC1'
    endian = '>' if msg.is_bigendian else '<'
    pixels = np.ndarray(
        (msg.height, msg.width), dtype=endian + 'f4', buffer=msg.data,
        strides=(msg.step, 4),
    )
    finite = pixels[np.isfinite(pixels)]
    if not finite.size:
        return 'keine gültigen Temperaturpixel'
    return (
        f'{msg.width} × {msg.height} · min {finite.min():.2f} · '
        f'Median {np.median(finite):.2f} · max {finite.max():.2f} °C'
    )


def lidar_summary(msg):
    """Describe the point cloud using its organised scan dimensions."""
    count = msg.width * msg.height
    base = f'{count} Punkte/Scan'
    fields = {field.name: field for field in msg.fields}
    formats = {PointField.FLOAT32: 'f4', PointField.FLOAT64: 'f8'}
    if not count or not all(axis in fields and fields[axis].datatype in formats for axis in 'xyz'):
        return base
    endian = '>' if msg.is_bigendian else '<'
    layout = np.dtype({
        'names': tuple('xyz'),
        'formats': [endian + formats[fields[axis].datatype] for axis in 'xyz'],
        'offsets': [fields[axis].offset for axis in 'xyz'],
        'itemsize': msg.point_step,
    })
    points = np.ndarray(
        (msg.height, msg.width), dtype=layout, buffer=msg.data,
        strides=(msg.row_step, msg.point_step),
    )
    distances = np.hypot(np.hypot(points['x'], points['y']), points['z'])
    valid = distances[np.isfinite(distances) & (distances > 0)]
    if not valid.size:
        return f'{base} · keine gültigen Abstände'
    return f'{base} · nächster Messpunkt {valid.min():.2f} m vom Sensor'


class SensorMonitor(Node):
    """Report camera, LiDAR and diagnostic activity for window 11."""
    def __init__(self):
        super().__init__('pv_sensor_topic_monitor', enable_rosout=False, start_parameter_services=False)
        self.streams = (
            ('RGB', RGB, Image, rgb_summary),
            ('RGB-Kalibrierung', RGB_INFO, CameraInfo, camera_info_summary),
            ('Thermal', THERMAL, Image, thermal_summary),
            ('Thermal-Kalibr.', THERMAL_INFO, CameraInfo, camera_info_summary),
            ('Rundum-LiDAR', LIDAR, PointCloud2, lidar_summary),
            ('Abwärts-LiDAR', LIDAR_DOWN, PointCloud2, lidar_summary),
        )
        self.latest = {}
        self.frame_counts = dict.fromkeys((topic for _, topic, _, _ in self.streams), 0)
        self.diagnostics = None
        self.last_render = monotonic()
        for _, topic, msg_type, _ in self.streams:
            self.create_subscription(
                msg_type, topic, lambda msg, topic=topic: self.record(topic, msg),
                qos_profile_sensor_data,
            )
        self.create_subscription(DiagnosticArray, DIAGNOSTICS, self.record_diagnostics, 10)
        self.render()
        self.create_timer(INTERVAL, self.render)

    def record(self, topic, message):
        """Cache the newest sample for the next terminal refresh."""
        self.latest[topic] = message
        self.frame_counts[topic] += 1

    def record_diagnostics(self, message):
        """Associate diagnostics with the relevant sensor display."""
        for status in message.status:
            if status.name == 'simulation_integration/thermal_converter':
                label = 'OK' if status.level == DiagnosticStatus.OK else 'Hinweis'
                self.diagnostics = (monotonic(), f'{label} · {status.message}')
                break

    def render(self):
        """Combine the latest observations into one terminal view."""
        now = monotonic()
        elapsed = now - self.last_render
        self.last_render = now
        lines = []
        for label, topic, _, summary in self.streams:
            count = self.frame_counts[topic]
            self.frame_counts[topic] = 0
            if count:
                try:
                    value = summary(self.latest[topic])
                except (ValueError, TypeError, BufferError):
                    value = 'Frame nicht auswertbar'
                lines.append(f'{label:17} {count / elapsed:4.1f} Hz · {value}')
            else:
                lines.append(f'{label:17}  0.0 Hz · keine neuen Daten')
        diagnostics = 'warte auf Diagnose'
        if self.diagnostics is not None and now - self.diagnostics[0] <= SOFT_TIMEOUT:
            diagnostics = self.diagnostics[1]
        lines.append(f'Thermal-Konverter {diagnostics}')
        lines.extend(topic_rows(self, (RGB, RGB_INFO, THERMAL, THERMAL_INFO, LIDAR, LIDAR_DOWN, '/tf_static', DIAGNOSTICS)))
        show('Paul · Sensor-Live-Topics', lines)


def main():
    """Run only the selected monitor and release ROS resources on exit."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('view', choices=('navigation', 'sensors'), nargs='?', default='navigation')
    options = parser.parse_args()
    rclpy.init(args=[])
    node = NavigationMonitor() if options.view == 'navigation' else SensorMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
