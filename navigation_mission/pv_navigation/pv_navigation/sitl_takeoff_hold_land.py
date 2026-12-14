#!/usr/bin/env python3
"""Exercise native PX4 takeoff, hover and landing in the local Gazebo SITL."""

from math import hypot, isfinite, nan
from pathlib import Path
from time import monotonic

from geometry_msgs.msg import Point
from px4_msgs.msg import (
    VehicleCommand,
    VehicleCommandAck,
    VehicleGlobalPosition,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
)
import rclpy
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray


HEIGHT_M = 3.0
HOLD_SECONDS = 5.0
STATUS_TOPIC = '/fmu/out/vehicle_status_v1'
LOCAL_TOPIC = '/fmu/out/vehicle_local_position_v1'
GLOBAL_TOPIC = '/fmu/out/vehicle_global_position'
LAND_TOPIC = '/fmu/out/vehicle_land_detected'
COMMAND_TOPIC = '/fmu/in/vehicle_command'
SOURCE_SYSTEM = 255
SOURCE_COMPONENT = 191

TAKEOFF = VehicleCommand.VEHICLE_CMD_NAV_TAKEOFF
ARM = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
LAND = VehicleCommand.VEHICLE_CMD_NAV_LAND
ARMED = VehicleStatus.ARMING_STATE_ARMED
DISARMED = VehicleStatus.ARMING_STATE_DISARMED
TAKEOFF_MODES = (
    VehicleStatus.NAVIGATION_STATE_AUTO_TAKEOFF,
    VehicleStatus.NAVIGATION_STATE_AUTO_LOITER,
)


def local_sitl_running():
    """Verify that the expected PX4 SITL executable is running on this host."""
    expected = (Path.home() / 'pv_platform/PX4-Autopilot/build/px4_sitl_default/bin/px4')
    if not expected.is_file():
        return False
    executable = expected.resolve()
    matches = 0
    for process in Path('/proc').iterdir():
        if process.name.isdigit():
            try:
                if (process / 'exe').resolve(strict=True) == executable:
                    matches += 1
            except OSError:
                continue
    return matches == 1


class TakeoffTest(Node):
    """Run one flight test when explicitly requested."""

    def __init__(self, name='sitl_takeoff_hold_land', test_name='sitl_takeoff_test'):
        super().__init__(name)
        self.takeoff_height = HEIGHT_M
        self.hold_seconds = HOLD_SECONDS
        self.samples = {}
        self.phase = 'idle'
        self.last_clock = 0
        self.clock_advanced = 0.0
        self.target = None
        self.origin = None
        self.settled_since = None
        self.deadline = 0.0
        self.peak_height = 0.0
        self.failure = ''
        self.telemetry_topics = (STATUS_TOPIC, LOCAL_TOPIC, GLOBAL_TOPIC, LAND_TOPIC)
        for msg_type, topic in zip(
            (VehicleStatus, VehicleLocalPosition, VehicleGlobalPosition, VehicleLandDetected),
            self.telemetry_topics,
        ):
            self.create_subscription(
                msg_type, topic, lambda msg, key=topic: self.record(key, msg),
                qos_profile_sensor_data,
            )
        self.create_subscription(
            VehicleCommandAck, '/fmu/out/vehicle_command_ack', self.on_ack,
            qos_profile_sensor_data,
        )
        self.commands = self.create_publisher(VehicleCommand, COMMAND_TOPIC, 10)
        self.markers = self.create_publisher(MarkerArray, '/pv/navigation/survey_preview', 10)
        self.create_service(Trigger, f'/pv/navigation/start_{test_name}', self.start)
        self.create_service(Trigger, f'/pv/navigation/land_{test_name}', self.land)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.1, self.tick, clock=self.steady_clock)
        self.get_logger().info('SITL-Starttest bereit. Warte auf den ausdrücklichen Startbefehl.')

    def sim_seconds(self):
        """Get the current Gazebo time in seconds."""
        return self.get_clock().now().nanoseconds / 1e9

    def record(self, topic, msg):
        """Remember the last message and its receipt time in simulation time."""
        self.samples[topic] = (self.sim_seconds(), msg)

    def latest(self, topic):
        """Read a sample only if it is current for this simulation clock."""
        receipt, msg = self.samples.get(topic, (0.0, None))
        return msg if 0.0 <= self.sim_seconds() - receipt <= 2.5 else None

    def single_vehicle(self):
        """Require one telemetry publisher and one PX4 command recipient."""
        return (
            all(self.count_publishers(topic) == 1 for topic in self.telemetry_topics)
            and self.commands.get_subscription_count() == 1
        )

    def simulation_advancing(self):
        """Distinguish an active simulation clock from wall time or a pause."""
        return (
            self.get_parameter('use_sim_time').value
            and self.last_clock > 0
            and monotonic() - self.clock_advanced <= 2.0
        )

    def start(self, request, response):
        """Validate the service request before entering the takeoff sequence."""
        return self.prepare_takeoff(response)

    def prepare_takeoff(self, response, *, check_only=False):
        """Check the simulator and request native takeoff before arming."""
        if self.phase != 'idle':
            response.message = 'Es läuft bereits ein Starttest.'
            return response
        if not self.simulation_advancing():
            response.message = 'Die Gazebo-Simulationszeit läuft noch nicht.'
            return response
        if not local_sitl_running() or not self.single_vehicle():
            response.message = 'Erwartet wird genau eine lokale PX4-SITL-Instanz mit ROS-Telemetrie.'
            return response

        status, local, global_pos, land = map(self.latest, self.telemetry_topics)
        if any(msg is None for msg in (status, local, global_pos, land)):
            response.message = 'PX4-Status, Position oder Landemeldung fehlen noch.'
            return response
        if (
            status.arming_state != DISARMED or not land.landed
            or status.failsafe or not status.pre_flight_checks_pass
            or not status.system_id or not status.component_id
        ):
            response.message = 'PX4 muss am Boden, disarmed und startbereit sein.'
            return response
        if not (
            local.xy_valid and local.z_valid and global_pos.lat_lon_valid and global_pos.alt_valid
            and all(isfinite(v) for v in (local.x, local.y, local.z, global_pos.alt))
        ):
            response.message = 'Die lokale Position oder globale Höhe ist noch ungültig.'
            return response

        if check_only:
            response.success = True
            return response
        self.target = (status.system_id, status.component_id)
        self.origin = (local.x, local.y, local.z)
        self.reset_counters = (local.xy_reset_counter, local.z_reset_counter)
        self.peak_height = 0.0
        self.failure = ''
        self.settled_since = None
        self.phase = 'takeoff'
        self.deadline = self.sim_seconds() + 6.0
        self.send(TAKEOFF, param7=float(global_pos.alt) + self.takeoff_height)
        self.draw(local)
        response.success = True
        response.message = 'PX4-Startmodus angefragt. Die Phasen erscheinen im Testterminal.'
        return response

    def send(self, command, param1=0.0, param7=nan, param2=0.0, param3=0.0):
        """Address a native PX4 command to the identified simulator."""
        message = VehicleCommand()
        message.timestamp = self.get_clock().now().nanoseconds // 1_000
        message.command = command
        message.target_system, message.target_component = self.target
        message.source_system = SOURCE_SYSTEM
        message.source_component = SOURCE_COMPONENT
        message.from_external = True
        message.param1 = param1
        message.param2 = param2
        message.param3 = param3
        message.param4 = nan
        message.param5 = nan
        message.param6 = nan
        message.param7 = param7
        self.commands.publish(message)

    def on_ack(self, msg):
        """Arm only after PX4 accepts the requested takeoff mode."""
        if (msg.target_system, msg.target_component) != (SOURCE_SYSTEM, SOURCE_COMPONENT):
            return
        expected = {'takeoff': TAKEOFF, 'arming': ARM, 'landing': LAND}.get(self.phase)
        if msg.command != expected or msg.result == VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS:
            return
        if msg.result != VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED:
            reason = f'PX4 hat Kommando {msg.command} abgelehnt (Ergebnis {msg.result}).'
            if self.phase == 'landing' or self.phase == 'takeoff':
                self.finish(reason)
            else:
                self.request_land(reason)
            return
        if self.phase == 'takeoff':
            status = self.latest(STATUS_TOPIC)
            if (
                not self.simulation_advancing() or status is None
                or status.arming_state != DISARMED or status.failsafe
                or not status.pre_flight_checks_pass or not self.single_vehicle()
                or (status.system_id, status.component_id) != self.target
            ):
                self.finish('Armierung abgebrochen. PX4 ist nicht mehr eindeutig startbereit.')
                return
            self.phase = 'arming'
            self.deadline = self.sim_seconds() + 8.0
            self.send(ARM, param1=1.0)

    def land(self, request, response):
        """Request an early landing for an active test."""
        if self.phase == 'landing':
            response.success = True
            response.message = 'Landung läuft bereits.'
        elif self.phase != 'idle' and self.request_land('Test manuell beendet.'):
            response.success = True
            response.message = 'PX4-Landung angefordert.'
        else:
            response.message = 'Kein aktiver Test mit erreichbarem PX4.'
        return response

    def request_land(self, reason=''):
        """Hand control to the native PX4 landing mode."""
        status = self.latest(STATUS_TOPIC)
        if (
            status is None or not self.single_vehicle()
            or (status.system_id, status.component_id) != self.target
        ):
            self.finish('Landebefehl nicht gesendet: PX4-Telemetrie oder Zuordnung fehlt.')
            return False
        self.failure = reason
        self.phase = 'landing'
        self.deadline = self.sim_seconds() + 45.0
        self.send(LAND)
        self.get_logger().info('PX4-Landung angefordert.' + (f' {reason}' if reason else ''))
        return True

    def observe_clock(self):
        """Track clock progress and discard state after a simulation reset."""
        clock = self.get_clock().now().nanoseconds
        if clock < self.last_clock:
            self.samples.clear()
            self.clock_advanced = float('-inf')
            if self.phase != 'idle':
                self.finish('Simulationsuhr zurückgesetzt. Test beendet.')
        elif clock > self.last_clock:
            self.clock_advanced = monotonic()

        self.last_clock = clock

    def tick(self):
        """Track measured hover time and finish only after landing and disarm."""
        self.observe_clock()
        if self.phase == 'idle' or not self.simulation_advancing():
            return

        now = self.sim_seconds()
        status = self.latest(STATUS_TOPIC)
        local = self.latest(LOCAL_TOPIC)
        land = self.latest(LAND_TOPIC)
        if status is not None and status.failsafe:
            self.finish('PX4-Failsafe aktiv. PX4 übernimmt.')
            return
        if self.phase == 'landing':
            if (
                local is not None and local.xy_valid and local.z_valid
                and all(isfinite(value) for value in (local.x, local.y, local.z))
                and (local.xy_reset_counter, local.z_reset_counter) == self.reset_counters
            ):
                self.draw(local)
            if (
                status is not None and land is not None
                and land.landed and status.arming_state == DISARMED
            ):
                result = self.failure or f'Test bestanden. Spitzenhöhe {self.peak_height:.2f} m.'
                self.on_landed(result)
            elif now >= self.deadline:
                self.finish('Zeitlimit: Landung und Disarm wurden nicht bestätigt.')
            return

        if self.phase in ('takeoff', 'arming'):
            if self.phase == 'arming' and status is not None and status.arming_state == ARMED:
                self.phase = 'climb'
                self.deadline = now + 30.0
                self.get_logger().info('PX4 ist armed. Prüfe den Steigflug.')
            elif now >= self.deadline:
                self.request_land('Zeitlimit beim Wechsel in den Startmodus oder beim Armieren.')
            return

        if status is not None and status.nav_state not in TAKEOFF_MODES:
            self.finish('PX4 hat den Start-/Haltemodus verlassen.')
            return
        if now >= self.deadline:
            self.request_land('Sollhöhe wurde nicht fünf Sekunden stabil gehalten.')
            return

        if status is None or local is None or not local.z_valid or not local.xy_valid:
            self.settled_since = None
            return
        if (local.xy_reset_counter, local.z_reset_counter) != self.reset_counters:
            self.request_land('PX4 hat die lokale Positionsreferenz zurückgesetzt.')
            return

        height = self.origin[2] - local.z
        lateral = hypot(local.x - self.origin[0], local.y - self.origin[1])
        if not all(isfinite(v) for v in (height, lateral, local.vz)):
            self.settled_since = None
            return

        self.peak_height = max(self.peak_height, height)
        self.draw(local)
        stable = abs(height - self.takeoff_height) <= 0.4 and lateral <= 0.75 and abs(local.vz) <= 0.35
        if not stable:
            self.settled_since = None
        elif self.settled_since is None:
            self.settled_since = now
            self.get_logger().info(
                f'Sollhöhe erreicht. Ist {height:.2f} m. Halte {self.hold_seconds:g} Sekunden.'
            )
        elif now - self.settled_since >= self.hold_seconds:
            self.on_hold_complete()

    def on_hold_complete(self):
        """Leave the hover phase once the measured position is stable."""
        self.request_land()

    def on_landed(self, result):
        """Complete the test after PX4 confirms landing and disarm."""
        self.finish(result)

    def draw(self, local, target_height=None):
        """Show target height and measured position in the existing RViz display."""
        north, east, down = self.origin
        height = down - local.z
        if target_height is None:
            target_height = self.takeoff_height
        line = Marker()
        line.header.frame_id = 'map'
        line.ns = 'sitl_takeoff_test'
        line.id = 0
        line.type = Marker.LINE_STRIP
        line.pose.orientation.w = 1.0
        line.scale.x = 0.08
        line.color.r, line.color.b, line.color.a = 0.75, 1.0, 1.0
        line.points = [
            Point(x=east, y=north, z=-down),
            Point(x=east, y=north, z=-down + target_height),
        ]
        label = Marker()
        label.header.frame_id = 'map'
        label.ns = line.ns
        label.id = 1
        label.type = Marker.TEXT_VIEW_FACING
        label.pose.position = Point(x=local.y, y=local.x, z=-local.z + 0.35)
        label.pose.orientation.w = 1.0
        label.scale.z = 0.30
        label.color.r = label.color.g = label.color.b = label.color.a = 1.0
        label.text = f'Soll {target_height:.1f} m | Ist {height:.2f} m'
        self.markers.publish(MarkerArray(markers=[line, label]))

    def finish(self, message):
        """Return to idle and clear markers for the completed test."""
        self.phase = 'idle'
        self.get_logger().info(message)
        deletes = []
        for marker_id in (0, 1):
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.ns = 'sitl_takeoff_test'
            marker.id = marker_id
            marker.action = Marker.DELETE
            deletes.append(marker)
        self.markers.publish(MarkerArray(markers=deletes))


def main(args=None):
    """Run the test as a separate node in the Ubuntu simulator."""
    rclpy.init(args=args)
    node = TakeoffTest()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
