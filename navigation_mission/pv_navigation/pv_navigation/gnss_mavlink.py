"""Send WGS84 position targets to the single local PX4 SITL instance."""

from math import isfinite
from time import monotonic

from pv_navigation.gnss_coordinates import map_to_geographic


HEARTBEAT_MAX_AGE_S = 3.0
DEGREES_TO_DEGE7 = 10_000_000


class GlobalPositionStream:
    """Track the PX4 heartbeat and send position-only MAVLink setpoints."""

    def __init__(self, source_system, source_component):
        self.connection = None
        self.error = ''
        self.vehicle = None
        self.last_heartbeat = 0.0
        try:
            from pymavlink import mavutil

            self.mavlink = mavutil.mavlink
            self.connection = mavutil.mavlink_connection(
                'udpin:127.0.0.1:14540',
                source_system=source_system,
                source_component=source_component,
            )
        except (ImportError, OSError) as error:
            self.error = str(error)

    def poll(self):
        """Receive a bounded batch so the ROS control loop never waits for UDP."""
        if self.connection is None:
            return
        try:
            for _ in range(64):
                message = self.connection.recv_msg()
                if message is None:
                    return
                if (
                    message.get_type() == 'HEARTBEAT'
                    and message.autopilot == self.mavlink.MAV_AUTOPILOT_PX4
                ):
                    self.vehicle = (message.get_srcSystem(), message.get_srcComponent())
                    self.last_heartbeat = monotonic()
        except OSError as error:
            self.error = str(error)
            self.vehicle = None

    def ready(self, target):
        """Require a recent heartbeat from the PX4 vehicle selected for this flight."""
        return (
            self.connection is not None
            and self.vehicle == target
            and target is not None
            and monotonic() - self.last_heartbeat <= HEARTBEAT_MAX_AGE_S
        )

    def send(self, time_ms, target, origin, altitude_amsl, north, east, up):
        """Send latitude/longitude and altitude above mean sea level."""
        if not self.ready(target):
            raise OSError('Kein aktueller MAVLink-Heartbeat vom erwarteten PX4.')
        if not all(isfinite(value) for value in (altitude_amsl, north, east, up)):
            raise ValueError('Die globale Sollposition ist ungültig.')

        latitude, longitude = map_to_geographic(
            origin.latitude_deg, origin.longitude_deg, east, north
        )
        mav = self.mavlink
        mask = (
            mav.POSITION_TARGET_TYPEMASK_VX_IGNORE | mav.POSITION_TARGET_TYPEMASK_VY_IGNORE
            | mav.POSITION_TARGET_TYPEMASK_VZ_IGNORE | mav.POSITION_TARGET_TYPEMASK_AX_IGNORE
            | mav.POSITION_TARGET_TYPEMASK_AY_IGNORE | mav.POSITION_TARGET_TYPEMASK_AZ_IGNORE
            | mav.POSITION_TARGET_TYPEMASK_YAW_IGNORE | mav.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )
        self.connection.mav.set_position_target_global_int_send(
            time_ms % (1 << 32), *target, mav.MAV_FRAME_GLOBAL_INT, mask,
            round(latitude * DEGREES_TO_DEGE7), round(longitude * DEGREES_TO_DEGE7),
            altitude_amsl + up, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        )

    def close(self):
        """Release the local MAVLink connection when the node shuts down."""
        if self.connection is not None:
            self.connection.close()
