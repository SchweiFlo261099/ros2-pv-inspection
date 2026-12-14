"""Publish the PX4 GNSS estimate using ROS coordinates and acquisition time."""

from math import isfinite

from px4_msgs.msg import SensorGps
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus


# PX4-Fix-Typen: 2D, 3D, Differential-GNSS, RTK Float und RTK Fixed.
POSITION_FIX_TYPES = (2, 3, 4, 5, 6)
HEIGHT_FIX_TYPES = (3, 4, 5, 6)


class GnssPublisher:
    """Übersetzt die PX4-Sensormessung in eine ROS-GNSS-Nachricht."""

    def __init__(self, node):
        self.node = node

        # Name des Antennen-Frames. Er muss zum Sensor-TF des Teams passen.
        node.declare_parameter('gnss_frame_id', 'gnss_link')

        self.publisher = node.create_publisher(
            NavSatFix,
            '/pv/gnss/fix',
            qos_profile_sensor_data,
        )
        self.subscription = node.create_subscription(
            SensorGps,
            '/fmu/out/vehicle_gps_position',
            self.on_gps,
            qos_profile_sensor_data,
        )

    def on_gps(self, message):
        """Veröffentlicht eine GNSS-Messung mit ihrem PX4-Messzeitpunkt."""
        sample_us = int(message.timestamp_sample)
        if (
            not self.node.get_parameter('use_sim_time').value
            or self.node.get_clock().now().nanoseconds == 0
            or sample_us <= 0
        ):
            return

        fix = NavSatFix()
        fix.header.frame_id = self.node.get_parameter('gnss_frame_id').value
        seconds, microseconds = divmod(sample_us, 1_000_000)
        fix.header.stamp.sec = seconds
        fix.header.stamp.nanosec = microseconds * 1_000

        latitude = float(message.latitude_deg)
        longitude = float(message.longitude_deg)
        altitude = float(message.altitude_ellipsoid_m)

        has_position = (
            message.fix_type in POSITION_FIX_TYPES
            and -90.0 <= latitude <= 90.0
            and -180.0 <= longitude <= 180.0
        )
        has_height = (
            has_position
            and message.fix_type in HEIGHT_FIX_TYPES
            and isfinite(altitude)
        )

        fix.status.status = (
            NavSatStatus.STATUS_FIX if has_position else NavSatStatus.STATUS_NO_FIX
        )
        # SensorGps nennt hier keine einzelnen Satellitensysteme.
        fix.status.service = 0

        fix.latitude = latitude if has_position else float('nan')
        fix.longitude = longitude if has_position else float('nan')
        fix.altitude = altitude if has_height else float('nan')

        # EPH und EPV sind Genauigkeitsschätzungen in Metern. Für die
        # Varianz quadrieren wir sie und verwenden EPH für Ost und Nord.
        eph = float(message.eph)
        epv = float(message.epv)
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        if has_height and isfinite(eph) and isfinite(epv) and eph > 0 and epv > 0:
            fix.position_covariance[0] = eph ** 2
            fix.position_covariance[4] = eph ** 2
            fix.position_covariance[8] = epv ** 2
            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED

        self.publisher.publish(fix)
