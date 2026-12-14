"""Bind the ROS map to one PX4 geographic reference and detect estimator resets."""

from dataclasses import dataclass
from math import isfinite

from px4_msgs.msg import VehicleGlobalPosition, VehicleLocalPosition
from rclpy.qos import qos_profile_sensor_data


@dataclass(frozen=True)
class MapOrigin:
    """Geografische Koordinaten des lokalen Nullpunkts (0, 0, 0)."""

    latitude_deg: float
    longitude_deg: float
    altitude_ellipsoid_m: float
    reference_time_us: int


class MapOriginTracker:
    """Bestimmt den Kartenursprung aus der geografischen PX4-Referenz."""

    def __init__(self, node):
        self.node = node
        self.origin = None
        self._reference = None

        self.local_subscription = node.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self.on_local_position,
            qos_profile_sensor_data,
        )
        self.global_subscription = node.create_subscription(
            VehicleGlobalPosition,
            '/fmu/out/vehicle_global_position',
            self.on_global_position,
            qos_profile_sensor_data,
        )

    def on_local_position(self, message):
        """Liest den von PX4 festgelegten geografischen Nullpunkt."""
        reference = None
        if message.xy_global and message.z_global and message.ref_timestamp > 0:
            latitude = float(message.ref_lat)
            longitude = float(message.ref_lon)
            altitude = float(message.ref_alt)

            if (
                -90.0 <= latitude <= 90.0
                and -180.0 <= longitude <= 180.0
                and isfinite(altitude)
            ):
                reference = (
                    int(message.ref_timestamp), latitude, longitude, altitude
                )

        # Bei einer neuen oder ungültigen Referenz den alten Ursprung verwerfen.
        if reference != self._reference:
            self._reference = reference
            self.origin = None

    def on_global_position(self, message):
        """Rechnet die Höhe des Kartenursprungs auf WGS84-Ellipsoidhöhe um."""
        if self._reference is None or self.origin is not None:
            return

        reference_time, latitude, longitude, reference_amsl = self._reference
        if (
            not message.lat_lon_valid
            or not message.alt_valid
            or message.timestamp_sample < reference_time
        ):
            return

        current_amsl = float(message.alt)
        current_ellipsoid = float(message.alt_ellipsoid)
        if not isfinite(current_amsl) or not isfinite(current_ellipsoid):
            return

        # Beide Höhen beschreiben dieselbe globale Positionsschätzung.
        # Ihre Differenz überträgt den Höhenbezug auf den lokalen Nullpunkt.
        height_offset = current_ellipsoid - current_amsl
        self.origin = MapOrigin(
            latitude_deg=latitude,
            longitude_deg=longitude,
            altitude_ellipsoid_m=reference_amsl + height_offset,
            reference_time_us=reference_time,
        )

        self.node.get_logger().info(
            f'Kartenursprung: lat={latitude:.8f}°, lon={longitude:.8f}°, '
            f'Ellipsoidhöhe={self.origin.altitude_ellipsoid_m:.3f} m, '
            f'Höhenversatz={height_offset:.3f} m'
        )
