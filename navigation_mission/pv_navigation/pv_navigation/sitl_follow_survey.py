#!/usr/bin/env python3
"""Fly a confirmed survey preview in the local Gazebo simulator."""

from collections import deque
from math import dist, hypot, isfinite
from uuid import uuid4

from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from pv_interfaces.msg import MissionContext, ModuleMeasurement, ThermalReport
from pv_interfaces.srv import FreezeModuleMap
from pv_navigation.gnss_coordinates import current_gnss_fix, map_to_geographic
from pv_navigation.map_origin import MapOriginTracker
from px4_msgs.msg import VehicleCommand, VehicleCommandAck
from px4_msgs.msg import VehicleStatus
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from visualization_msgs.msg import Marker, MarkerArray

from mission_action import MissionAction, goal_fields, matches
from gnss_mavlink import GlobalPositionStream
from lidar_flight import MAX_SAMPLE_AGE_S, LidarInputs, ceiling_blocked, forward_blocked
from sitl_takeoff_hold_land import (
    ARMED, DISARMED, LAND_TOPIC, LOCAL_TOPIC, SOURCE_COMPONENT, SOURCE_SYSTEM, STATUS_TOPIC,
    TAKEOFF_MODES, TakeoffTest,
)


OFFBOARD = VehicleStatus.NAVIGATION_STATE_OFFBOARD
HOLD = VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
SET_MODE = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
PX4_CUSTOM_MODE_ENABLED = 1.0
PX4_CUSTOM_MAIN_MODE_AUTO = 4.0
PX4_CUSTOM_SUB_MODE_AUTO_LOITER = 3.0
GROUND_HOLD_TIMEOUT_S = 10.0
FREEZE_TIMEOUT_S = 5.0
MEASUREMENT_TIMEOUT_S = 12.0
INSPECTION_CORRIDOR_M = 1.25
ROUTE_PHASES = ('offboard_warmup', 'offboard_switch', 'route', 'freeze_map')
SPEED_MPS = 0.65
VERTICAL_SPEED_MPS = 0.40
INITIAL_CLIMB_M = 3.0
MAX_CLIMB_M = 16.0
ROOF_CLEARANCE_M = 4.0
ROOF_TRACK_TOLERANCE_M = 0.20
ROOF_RESUME_M = 0.12
ROOF_SLOWDOWN_M = 0.08
ROOF_DEADBAND_M = 0.04
ROOF_ACQUISITION_S = 10.0
ROOF_STEP_THRESHOLD_M = 0.80
ROOF_STEP_AGREEMENT_M = 0.15
ROOF_STEP_SAMPLES = 3
SENSOR_WAIT_S = 6.0
OBSTACLE_WAIT_S = 22.0


def mission_points(preview, origin):
    """Return NED goals, climb height and the number of survey goals before return."""
    if len(preview) < 3 or not all(isfinite(v) for point in preview for v in point):
        raise ValueError('Zuerst eine Dachfläche mit gültiger Flugvorschau bestätigen.')
    if not all(isfinite(value) for value in origin):
        raise ValueError('Die PX4-Startposition ist ungültig.')
    north, east, down = origin
    start, climb = preview[:2]
    current_xy = (north, east)
    if dist(current_xy, (start[1], start[0])) > 0.5 or abs(-down - start[2]) > 0.35:
        raise ValueError('Die Startposition hat sich geändert. Fläche neu bestätigen.')
    height = climb[2]
    if (
        dist(start[:2], climb[:2]) > 0.05 or height <= -down
        or any(abs(z - height) > 0.05 for _, _, z in preview[1:])
    ):
        raise ValueError('Die Vorschau braucht einen senkrechten Start und konstante Flughöhe.')

    outbound = [current_xy]
    for x, y, _ in preview[2:]:
        if dist(outbound[-1], (y, x)) > 1e-4:
            outbound.append((y, x))
    if len(outbound) < 2:
        raise ValueError('Die Flugvorschau enthält keine horizontale Route.')
    goals = outbound[1:]
    survey_goal_count = len(goals)
    if dist(goals[-1], current_xy) > 1e-4:
        # At constant cruise height, the direct segment is the shortest return.
        goals.append(current_xy)
    return goals, height + down, survey_goal_count


def inspection_waypoints(module_map, survey, roof_up):
    """Follow flown survey segments in reverse, visiting nearby module centers."""
    if module_map.header.frame_id != 'map':
        raise ValueError('Die Modulkarte liegt nicht im Kartenframe map.')
    module_ids = [module.id for module in module_map.modules]
    if any(module_id <= 0 for module_id in module_ids) or len(set(module_ids)) != len(module_ids):
        raise ValueError('Die Modulkarte enthält ungültige oder mehrdeutige Modul-IDs.')

    segments = list(zip(survey, survey[1:])) or [(survey[0], survey[0])]
    groups = [[] for _ in segments]
    skipped = []
    for module in module_map.modules:
        position = module.pose.pose.position
        if (
            not all(map(isfinite, (position.x, position.y, position.z)))
            or abs(position.z - roof_up) > INSPECTION_CORRIDOR_M
        ):
            skipped.append(module.id)
            continue
        target = (position.y, position.x)
        projections = []
        for index, (start, end) in enumerate(segments):
            dn, de = end[0] - start[0], end[1] - start[1]
            length_squared = dn * dn + de * de
            along = 0.0
            if length_squared:
                along = max(0.0, min(1.0, (
                    (target[0] - start[0]) * dn + (target[1] - start[1]) * de
                ) / length_squared))
            point = (start[0] + along * dn, start[1] + along * de)
            projections.append((dist(point, target), -index, along, point))
        distance, neg_index, along, point = min(projections)
        if distance > INSPECTION_CORRIDOR_M:
            skipped.append(module.id)
        else:
            groups[-neg_index].append((along, module.id, point, target))

    route = []
    previous = survey[-1]
    for index in reversed(range(len(segments))):
        for _, module_id, projection, target in sorted(groups[index], reverse=True):
            if dist(previous, projection) > 0.01:
                route.append((projection, None))
            route.append((target, module_id))
            previous = target
            if dist(previous, projection) > 0.01:
                route.append((projection, None))
                previous = projection
        start = segments[index][0]
        if dist(previous, start) > 0.01:
            route.append((start, None))
            previous = start
    while route and route[-1][1] is None:
        route.pop()
    return route, skipped


class SurveyFlight(TakeoffTest):
    """Run the saved flight preview on explicit request and return to takeoff."""

    def __init__(self):
        super().__init__(name='sitl_follow_survey', test_name='sitl_survey_flight')
        self.house_id = self.declare_parameter('house_id', 'house_01').value
        self.hold_seconds = 2.0
        self.preview = []
        self.survey_xy = []
        self.plan_publisher = self.create_publisher(Path, '/pv/mission/path', 10)
        self.goals = []
        self.command_xy = None
        self.segment = 0
        self.arrived_since = None
        self.last_step = 0.0
        self.trace = deque(maxlen=4000)
        self.trace_enabled = False
        self.trace_publisher = self.create_publisher(MarkerArray, '/pv/navigation/survey_preview', 10)
        self.global_setpoints = GlobalPositionStream(SOURCE_SYSTEM, SOURCE_COMPONENT)
        self.flight_map_origin = None
        self.reference_amsl = None
        self.latest_fix = None
        self.fix_subscription = self.create_subscription(
            NavSatFix, '/pv/gnss/fix', self.on_gnss_fix, qos_profile_sensor_data,
        )
        retained = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(Path, '/pv/navigation/flight_preview', self.on_preview, retained)
        self.create_subscription(Path, '/pv/navigation/survey_path', self.on_survey_path, retained)
        self.mission_publisher = self.create_publisher(
            MissionContext, '/pv/mission/context', retained
        )
        self.create_subscription(ThermalReport, '/pv/thermal/report', self.on_thermal_report, retained)
        self.map_origin_tracker = MapOriginTracker(self)
        self.mission_context = None
        self.freeze_client = self.create_client(FreezeModuleMap, '/pv/modules/freeze')
        self.freeze_future = None
        self.frozen_map = None
        self.return_error = ''
        self.lidar = LidarInputs(self)
        self.survey_roof_up = None
        self.command_up = None
        self.motion = 'approach'
        self.hold_reason = None
        self.clear_count = 0
        self.clear_stamp = 0.0
        self.avoiding_obstacle = False

        self.action = MissionAction(self)

    def selected_house(self):
        """Resolve the roof from the reviewed ENU track, excluding takeoff."""
        if self.house_id != 'both':
            return self.house_id
        east = [point[0] for point in self.preview[2:]]
        if east and min(east) > 0:
            return 'house_01'
        if east and max(east) < 0:
            return 'house_02'
        raise ValueError('Bitte nur ein Dach pro Flug auswählen.')

    def action_fields(self):
        """Derive action arguments from the same geographic reference as the preview."""
        return goal_fields(self.selected_house(), self.map_origin_tracker.origin,
                           self.preview, ROOF_CLEARANCE_M)

    def px4_state(self):
        """Read the PX4 state needed for the current navigation decision."""
        status = self.latest(STATUS_TOPIC)
        if status is None:
            return 'PX4-Status fehlt'
        return f'PX4 nav_state={status.nav_state}, arming_state={status.arming_state}'

    def publish_plan(self, height):
        """Publish the upcoming ENU waypoints whenever the route changes."""
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for north, east in self.goals:
            point = PoseStamped()
            point.header = path.header
            point.pose.position = Point(x=float(east), y=float(north), z=float(height))
            point.pose.orientation.w = 1.0
            path.poses.append(point)
        self.plan_publisher.publish(path)

    def on_survey_path(self, message):
        """Read the selected roof elevation as a surface-identification check."""
        self.survey_roof_up = None
        self.survey_xy = []
        if message.header.frame_id != 'map':
            return
        if not message.poses:
            # clear_survey_area publishes an empty map path. Forget the trace
            # even if RViz still holds a marker from a previous node instance.
            self.trace_enabled = False
            self.trace.clear()
            self.publish_trace()
            return
        heights = [item.pose.position.z for item in message.poses]
        if all(map(isfinite, heights)):
            self.survey_roof_up = max(heights)
            self.survey_xy = [(p.pose.position.x, p.pose.position.y) for p in message.poses]

    def on_preview(self, message):
        """Keep the latest confirmed preview for the next flight."""
        self.preview = []
        if message.header.frame_id != 'map':
            return
        for pose in message.poses:
            point = pose.pose.position
            self.preview.append((point.x, point.y, point.z))

    def on_gnss_fix(self, message):
        """Cache the latest fix for validation against the simulation clock."""
        self.latest_fix = message

    def same_flight_reference(self, local):
        """Check that the setpoint origin still belongs to the current estimator."""
        origin = self.flight_map_origin
        return (
            origin is not None and local is not None
            and local.xy_global and local.z_global
            and local.ref_timestamp == origin.reference_time_us
            and local.ref_alt == self.reference_amsl
            and self.map_origin_tracker.origin == origin
        )

    def start(self, request, response):
        """Validate the service request before entering the takeoff sequence."""
        if self.action.reserved:
            response.message = 'Ein Missionsauftrag ist bereits aktiv.'
            return response
        return self.prepare(response)

    def prepare(self, response, goal=None, *, check_only=False):
        """Check the same start conditions at goal acceptance and execution."""
        if self.phase == 'post_landing_hold':
            response.message = 'Landung abgeschlossen. Warte auf Hold und erfolgreichen Preflight.'
            return response
        if self.phase != 'idle':
            response.message = 'Es läuft bereits ein Flug.'
            return response
        local = self.latest(LOCAL_TOPIC)
        if local is None or not local.xy_valid or not local.z_valid:
            response.message = 'Es fehlt eine aktuelle PX4-Position.'
            return response
        status = self.latest(STATUS_TOPIC)
        if status is None or not self.global_setpoints.ready((status.system_id, status.component_id)):
            response.message = (
                'Kein aktueller PX4-MAVLink-Heartbeat an UDP 14540. '
                f'{self.global_setpoints.error}'
            ).strip()
            return response
        try:
            self.selected_house()
            goals, climb, survey_goal_count = mission_points(
                self.preview, (local.x, local.y, local.z)
            )
        except ValueError as error:
            response.message = str(error)
            return response

        map_origin = self.map_origin_tracker.origin
        if (
            map_origin is None or not local.xy_global or not local.z_global
            or map_origin.reference_time_us != local.ref_timestamp or not isfinite(local.ref_alt)
        ):
            response.message = 'Der geografische Kartenursprung von PX4 ist noch nicht verfügbar.'
            return response
        if not current_gnss_fix(
            self.latest_fix, self.get_clock().now().nanoseconds, map_origin.reference_time_us,
        ):
            response.message = 'Für den Start fehlt ein aktueller GNSS-Fix.'
            return response
        try:
            for north, east in goals:
                map_to_geographic(map_origin.latitude_deg, map_origin.longitude_deg, east, north)
        except ValueError as error:
            response.message = str(error)
            return response

        pose = (local.y, local.x, -local.z)
        if self.survey_roof_up is None or self.survey_roof_up < pose[2] + 0.6:
            response.message = 'Bestätige die Dachfläche mit RViz-Punkten auf dem Dach.'
            return response
        side, ceiling, _ = self.lidar.snapshot(self.sim_seconds())
        if side is None or ceiling is None:
            response.message = 'Rundum-LiDAR oder Aufwärts-LiDAR liefert noch keinen gültigen Scan.'
            return response
        # Reach the reviewed altitude before crossing the first panel row.
        start_height = max(INITIAL_CLIMB_M, climb)
        if start_height > MAX_CLIMB_M:
            response.message = 'Die Vorschau ist zu hoch (max. 16 m).'
            return response
        if goal is not None:
            try:
                fields = self.action_fields()
            except ValueError as error:
                response.message = str(error)
                return response
            if (not matches(goal, fields)
                    or self.survey_xy != [point[:2] for point in self.preview[2:]]
                    or not INITIAL_CLIMB_M <= climb <= MAX_CLIMB_M
                    or abs(self.preview[1][2] - self.survey_roof_up - ROOF_CLEARANCE_M) > 0.05):
                response.message = 'Haus, Ziel, Höhe oder Suchgebiet passt nicht zur Vorschau.'
                return response
            start_height = climb
        if ceiling_blocked(ceiling, pose, start_height):
            response.message = 'Über der Startposition ist der Steigweg blockiert.'
            return response

        if check_only:
            return self.prepare_takeoff(response, check_only=True)
        self.takeoff_height = start_height
        result = self.prepare_takeoff(response)
        if result.success:
            self.flight_map_origin = map_origin
            self.reference_amsl = float(local.ref_alt)
            self.thermal_enabled = goal is None or goal.thermal_enabled
            self.report_header = None
            self.result_measurements = {}
            self.open_mission(map_origin)
            self.goals = goals[:survey_goal_count]
            self.frozen_map = None
            self.return_error = ''
            self.command_xy = None
            self.command_up = pose[2] + start_height
            self.max_up = pose[2] + MAX_CLIMB_M
            self.highest_up = self.command_up
            self.roof_reference = self.survey_roof_up
            self.roof_up = None
            self.roof_stamp = 0.0
            self.roof_waiting = False
            self.roof_speed_scale = 1.0
            self.roof_step_candidate = None
            self.roof_step_samples = 0
            self.roof_search_started = 0.0
            self.roof_search_origin = None
            self.breadcrumbs = []
            self.inspection_ids = []
            self.thermal_measurements = {}
            self.measured_modules = set()
            self.motion = 'approach'
            self.hold_reason = None
            self.clear_count = 0
            self.clear_stamp = 0.0
            self.avoiding_obstacle = False
            self.segment = 0
            self.arrived_since = None
            self.publish_plan(self.preview[1][2])
            self.trace.clear()
            self.trace_enabled = True
            self.draw(local)
            result.message = (
                f'GNSS-/LiDAR-Dachflug angefragt: {survey_goal_count} Wegpunkte. '
                f'Startsteigflug {start_height:.1f} m, Dachabstand {ROOF_CLEARANCE_M:.1f} m.'
            )
        return result

    def open_mission(self, map_origin):
        """Reserve the ID for action feedback. Start mapping only at the first track."""
        context = MissionContext()
        mission_id = uuid4()
        context.mission_id.uuid = list(mission_id.bytes)
        context.house_id = self.selected_house()
        context.header.frame_id = 'map'
        context.header.stamp = self.get_clock().now().to_msg()
        context.started_at = context.header.stamp
        context.map_origin.header.frame_id = 'map'
        seconds, microseconds = divmod(map_origin.reference_time_us, 1_000_000)
        context.map_origin.header.stamp.sec = seconds
        context.map_origin.header.stamp.nanosec = microseconds * 1_000
        context.map_origin.latitude = map_origin.latitude_deg
        context.map_origin.longitude = map_origin.longitude_deg
        context.map_origin.altitude = map_origin.altitude_ellipsoid_m
        context.active = False
        context.phase = MissionContext.SURVEY
        self.mission_context = context
        self.get_logger().info(f'Anflug für {context.house_id}: {mission_id}')

    def publish_mission_phase(self, phase, *, active=True):
        """Publish a phase change with the same mission ID, start time and map origin."""
        if self.mission_context is None:
            return
        context = self.mission_context
        if not context.active and phase != MissionContext.SURVEY and active:
            # An aborted approach must not open a new map on the way home.
            return
        context.header.stamp = self.get_clock().now().to_msg()
        context.active = active
        context.phase = phase
        self.mission_publisher.publish(context)
        self.action.feedback()

    def close_mission(self, phase):
        """Publish the inactive terminal phase and release the current context."""
        self.publish_mission_phase(phase, active=False)
        self.mission_context = None

    def on_thermal_report(self, report):
        """Accept only usable images from the active mission and frozen map."""
        context = self.mission_context
        if (
            context is None or context.phase != MissionContext.INSPECTION
            or self.frozen_map is None
            or list(report.mission_id.uuid) != list(context.mission_id.uuid)
            or report.module_map_revision != self.frozen_map.revision
        ):
            return
        ids = [entry.module_id for entry in report.measurements]
        if (report.header.frame_id != 'map' or len(ids) != len(set(ids))
                or set(ids) != {module.id for module in self.frozen_map.modules}):
            return
        for measurement in report.measurements:
            if (
                measurement.module_id not in self.inspection_ids
                or measurement.state not in (
                    ModuleMeasurement.VALID_NORMAL, ModuleMeasurement.VALID_HOTSPOT,
                )
                or measurement.valid_pixel_count <= 0
                or not all(map(isfinite, (measurement.mean_temperature_c, measurement.max_temperature_c)))
            ):
                continue
            stamp = measurement.image_stamp
            stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            previous = self.thermal_measurements.get(measurement.module_id, 0)
            if previous < stamp_ns <= self.get_clock().now().nanoseconds:
                if (self.report_header is None or
                        (report.header.stamp.sec, report.header.stamp.nanosec) >
                        (self.report_header.stamp.sec, self.report_header.stamp.nanosec)):
                    self.report_header = report.header
                self.result_measurements[measurement.module_id] = measurement
                self.thermal_measurements[measurement.module_id] = stamp_ns

    def on_hold_complete(self):
        """Prepare Offboard while PX4 is holding at the requested height."""
        self.phase = 'offboard_warmup'
        self.command_xy = self.origin[:2]
        self.warmup_samples = 0
        self.deadline = self.sim_seconds() + 1.5

    def on_ack(self, message):
        """Handle a rejected mode change and pass native command ACKs through."""
        if (
            self.phase == 'takeoff'
            and message.command == VehicleCommand.VEHICLE_CMD_NAV_TAKEOFF
            and message.result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED
            and (message.target_system, message.target_component) == (SOURCE_SYSTEM, SOURCE_COMPONENT)
            and (
                not self.global_setpoints.ready(self.target)
                or not self.same_flight_reference(self.latest(LOCAL_TOPIC))
                or not current_gnss_fix(
                    self.latest_fix, self.get_clock().now().nanoseconds,
                    self.flight_map_origin.reference_time_us,
                )
            )
        ):
            self.finish('Armierung abgebrochen. MAVLink, Kartenursprung oder GNSS-Fix verloren.')
            return
        if self.phase not in ('offboard_switch', 'post_landing_hold') or message.command != SET_MODE:
            super().on_ack(message)
            return
        accepted = (
            VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED,
            VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS,
        )
        if (
            (message.target_system, message.target_component) == (SOURCE_SYSTEM, SOURCE_COMPONENT)
            and message.result not in accepted
        ):
            if self.phase == 'post_landing_hold':
                self.finish(f'PX4 hat Hold nach der Landung abgelehnt (Ergebnis {message.result}).')
            else:
                self.request_land(f'PX4 hat Offboard abgelehnt (Ergebnis {message.result}).')

    def on_landed(self, result):
        """Request Hold only after this flight's PX4 confirms landing and disarm."""
        self.close_mission(MissionContext.FAILED if self.failure else MissionContext.FINISHED)
        self.action.complete(self.failure or 'Mission beendet. Landung und Disarm bestätigt.', landed=True)
        self.get_logger().info(result)
        status = self.latest(STATUS_TOPIC)
        if (
            status is None or status.arming_state != DISARMED or status.failsafe
            or not self.single_vehicle() or (status.system_id, status.component_id) != self.target
        ):
            self.finish('Hold nicht angefordert: PX4-Zuordnung fehlt.')
            return
        self.phase = 'post_landing_hold'
        self.deadline = self.sim_seconds() + GROUND_HOLD_TIMEOUT_S
        if status.nav_state != HOLD:
            self.send(
                SET_MODE, param1=PX4_CUSTOM_MODE_ENABLED,
                param2=PX4_CUSTOM_MAIN_MODE_AUTO, param3=PX4_CUSTOM_SUB_MODE_AUTO_LOITER,
            )
        self.get_logger().info('Warte nach der Landung auf Hold und erfolgreichen Preflight.')

    def land(self, request, response):
        """Avoid sending a second landing command while PX4 is already on the ground."""
        if self.phase == 'post_landing_hold':
            response.success = True
            response.message = 'PX4 ist bereits gelandet und disarmed.'
            return response
        return super().land(request, response)

    def wait_for_ground_hold(self):
        """Release the flight node once PX4 confirms its ground-ready state."""
        self.observe_clock()
        if self.phase != 'post_landing_hold' or not self.simulation_advancing():
            return
        status = self.latest(STATUS_TOPIC)
        land = self.latest(LAND_TOPIC)
        if status is not None and (
            status.failsafe or status.arming_state != DISARMED
            or (status.system_id, status.component_id) != self.target
        ):
            self.finish('Hold-Prüfung abgebrochen: PX4 ist am Boden nicht mehr eindeutig bereit.')
        elif (
            status is not None and land is not None and land.landed
            and status.nav_state == HOLD and status.pre_flight_checks_pass and self.single_vehicle()
        ):
            self.finish('Hold aktiv. PX4 startbereit für den nächsten Dachflug.')
        elif self.sim_seconds() >= self.deadline:
            self.finish('Zeitlimit: Hold oder erfolgreicher Preflight nach der Landung fehlt.')

    def finish(self, message):
        """Mark any still-open survey as failed when the flight ends unexpectedly."""
        self.cancel_map_freeze()
        self.close_mission(MissionContext.FAILED)
        self.action.complete(message)
        self.command_up = None
        self.flight_map_origin = None
        self.reference_amsl = None
        super().finish(message)

    def observe_clock(self):
        """Discard LiDAR samples from an earlier simulation run."""
        if self.get_clock().now().nanoseconds < self.last_clock:
            self.lidar.clear()
        super().observe_clock()

    def request_land(self, reason=''):
        """Stop waiting for a map if landing interrupts the flight."""
        self.cancel_map_freeze()
        requested = super().request_land(reason)
        if (
            requested and self.mission_context is not None
            and self.mission_context.phase != MissionContext.RETURNING
        ):
            self.publish_mission_phase(MissionContext.RETURNING)
        return requested

    def cancel_map_freeze(self):
        """Release any pending request so it cannot affect another flight."""
        if self.freeze_future is not None:
            if not self.freeze_future.done():
                self.freeze_future.cancel()
            self.freeze_future = None

    def begin_map_freeze(self, now):
        """Hold the last survey waypoint while waiting for the frozen module map."""
        self.phase = 'freeze_map'
        self.deadline = now + FREEZE_TIMEOUT_S
        self.publish_mission_phase(MissionContext.PLANNING)
        self.get_logger().info('Erkundung abgeschlossen. Fordere die feste Modulkarte an.')

    def wait_for_map_freeze(self, now, actual):
        """Poll the service without interrupting the Offboard setpoint stream."""
        if now >= self.deadline:
            self.return_after_freeze(now, actual, 'Zeitlimit beim Warten auf /pv/modules/freeze.')
            return

        if self.freeze_future is None:
            if self.freeze_client.service_is_ready():
                request = FreezeModuleMap.Request()
                request.mission_id = self.mission_context.mission_id
                try:
                    self.freeze_future = self.freeze_client.call_async(request)
                except Exception as error:
                    self.return_after_freeze(now, actual, f'Freeze-Aufruf fehlgeschlagen: {error}')
            return

        if not self.freeze_future.done():
            return
        try:
            response = self.freeze_future.result()
        except Exception as error:
            self.return_after_freeze(now, actual, f'Freeze-Antwort fehlgeschlagen: {error}')
            return
        if not response.success:
            self.return_after_freeze(now, actual, f'Freeze abgelehnt: {response.reason}')
            return

        frozen_map = response.map
        if (
            not frozen_map.frozen or not frozen_map.modules or frozen_map.revision < 1
            or frozen_map.header.frame_id != 'map'
            or list(frozen_map.mission_id.uuid) != list(self.mission_context.mission_id.uuid)
        ):
            self.return_after_freeze(now, actual, 'Freeze lieferte keine gültige Karte für diese Mission.')
            return
        self.frozen_map = frozen_map
        self.get_logger().info(
            f'Modulkarte eingefroren: Revision {frozen_map.revision}, '
            f'{len(frozen_map.modules)} Modul(e).'
        )
        ids = [module.id for module in frozen_map.modules]
        if min(ids) <= 0 or len(set(ids)) != len(ids):
            self.frozen_map = None
            self.return_after_freeze(now, actual, 'Ungültige Modul-IDs.')
            return
        if not self.thermal_enabled:
            self.return_after_freeze(now, actual)
            return
        self.begin_inspection(now, actual)

    def begin_inspection(self, now, actual):
        """Keep the freeze revision and fly measurement points over its modules."""
        self.cancel_map_freeze()
        try:
            route, skipped = inspection_waypoints(self.frozen_map, self.goals, self.roof_reference)
        except ValueError as error:
            self.return_after_freeze(now, actual, str(error))
            return
        if not route:
            self.return_after_freeze(now, actual, 'Keine erreichbaren Messpunkte in der Modulkarte.')
            return
        if skipped:
            self.get_logger().warning(f'Module ohne plausiblen Messpunkt: {", ".join(map(str, skipped))}')
        self.goals, self.inspection_ids = zip(*route)
        self.goals = list(self.goals)
        self.command_xy = actual
        self.motion = 'inspection'
        self.phase = 'route'
        self.hold_reason = None
        self.segment = 0
        self.publish_mission_phase(MissionContext.INSPECTION)
        self.get_logger().info(
            f'INSPECTION aktiv. {sum(module_id is not None for module_id in self.inspection_ids)} '
            f'von {len(self.frozen_map.modules)} Modul(en) werden angeflogen.'
        )
        self.begin_route_segment(now)

    def wait_for_thermal_measurement(self, now):
        """Wait for a valid measurement taken after reaching this module."""
        module_id = self.inspection_ids[self.segment]
        if module_id is None:
            return True
        if self.measurement_arrived_ns is None:
            self.measurement_arrived_ns = self.get_clock().now().nanoseconds
            self.measurement_deadline = now + MEASUREMENT_TIMEOUT_S
            self.deadline = max(self.deadline, self.measurement_deadline + 1.0)
            self.get_logger().info(f'Messpunkt Modul {module_id} erreicht. Warte auf Thermalbericht.')
        if self.thermal_measurements.get(module_id, -1) >= self.measurement_arrived_ns:
            self.measured_modules.add(module_id)
            self.get_logger().info(f'Gültige Thermalmessung für Modul {module_id} empfangen.')
            return True
        if now >= self.measurement_deadline:
            self.get_logger().warning(f'Zeitlimit: Modul {module_id} blieb ohne gültige Messung.')
            return True
        return False

    def finish_inspection(self, now, actual):
        """Return with an incomplete mission result if any module is unmeasured."""
        missing = sorted({module.id for module in self.frozen_map.modules} - self.measured_modules)
        if missing:
            error = f'Inspektion unvollständig. Ungemessene Module: {", ".join(map(str, missing))}.'
            self.return_after_freeze(now, actual, error)
        else:
            self.get_logger().info(f'Inspektion vollständig. {len(self.measured_modules)} Modul(e) gemessen.')
            self.return_after_freeze(now, actual)

    def return_after_freeze(self, now, actual, error=''):
        """Try the direct monitored return even if the module map was unavailable."""
        self.cancel_map_freeze()
        self.return_error = error
        if error:
            self.get_logger().warning(f'{error} Rückflug wird ausgeführt.')
        self.publish_mission_phase(MissionContext.RETURNING)
        self.motion = 'return'
        self.phase = 'route'
        self.hold_reason = None
        self.clear_count = 0
        self.clear_stamp = 0.0
        self.avoiding_obstacle = False
        self.direct_return = True
        self.return_anchor = actual
        self.command_xy = actual
        self.goals = [self.origin[:2]]
        self.get_logger().info('Direkter Rückflug zur Startposition mit LiDAR-Prüfung.')
        self.begin_route_segment(now)

    def begin_route_segment(self, now):
        """Start tracking the current route from its first waypoint."""
        self.publish_plan(self.highest_up if self.motion == 'return' else self.command_up)
        self.segment = 0
        self.arrived_since = None
        self.last_step = now
        self.set_leg_deadline(now)

    def retrace_return(self, actual, now):
        """Backtrack to the direct-return start and then follow flown waypoints."""
        self.direct_return = False
        backtrack = (self.return_anchor, *reversed(self.breadcrumbs), self.origin[:2])
        self.goals = []
        previous = actual
        for point in backtrack:
            if dist(point, previous) > 0.15:
                self.goals.append(point)
                previous = point
        if not self.goals or self.goals[-1] != self.origin[:2]:
            self.goals.append(self.origin[:2])
        self.begin_route_segment(now)

    def stream(self):
        """Send a geographic target, including during Offboard warmup."""
        try:
            self.global_setpoints.send(
                self.get_clock().now().nanoseconds // 1_000_000,
                self.target, self.flight_map_origin, self.reference_amsl,
                *self.command_xy, self.command_up,
            )
        except (OSError, ValueError) as error:
            if self.phase != 'landing':
                self.request_land(f'Globaler Offboard-Sollwert nicht gesendet: {error}')
            return False
        return True

    def tick(self):
        """Use the existing launch and landing loop around the route follower."""
        self.global_setpoints.poll()
        self.action.poll_cancel()
        if self.phase == 'post_landing_hold':
            self.wait_for_ground_hold()
            return
        if self.phase not in ROUTE_PHASES:
            if self.phase == 'climb' and self.simulation_advancing():
                local = self.latest(LOCAL_TOPIC)
                if local is not None and local.xy_valid and local.z_valid:
                    pose = (local.y, local.x, -local.z)
                    remaining = self.command_up - pose[2]
                    _, ceiling, _ = self.lidar.snapshot(self.sim_seconds())
                    if remaining > 0.25 and (
                        ceiling is None or ceiling_blocked(ceiling, pose, remaining)
                    ):
                        self.request_land('Steigkorridor am Startplatz fehlt oder ist blockiert.')
                        return
            super().tick()
            status = self.latest(STATUS_TOPIC)
            if (
                self.phase == 'landing' and self.command_xy is not None
                and self.simulation_advancing() and status is not None
                and status.nav_state == OFFBOARD and self.single_vehicle()
                and self.global_setpoints.ready(self.target)
                and self.same_flight_reference(self.latest(LOCAL_TOPIC))
            ):
                self.stream()
            return

        self.observe_clock()
        if self.phase == 'idle' or not self.simulation_advancing():
            return
        if not self.single_vehicle():
            self.finish('PX4-Zuordnung verloren. Flugknoten gibt die Kontrolle ab.')
            return

        status = self.latest(STATUS_TOPIC)
        if status is None:
            self.finish('Keine aktuelle PX4-Statusmeldung. PX4 übernimmt.')
            return
        if (
            status.failsafe or status.arming_state != ARMED
            or (status.system_id, status.component_id) != self.target
            or status.nav_state not in (*TAKEOFF_MODES, OFFBOARD)
            or (self.phase in ('route', 'freeze_map') and status.nav_state != OFFBOARD)
        ):
            self.finish('PX4 hat den Flugmodus gewechselt. Flugknoten gibt die Kontrolle ab.')
            return

        local = self.latest(LOCAL_TOPIC)
        if (
            not self.global_setpoints.ready(self.target) or not self.same_flight_reference(local)
            or not (local.xy_valid and local.z_valid and local.v_xy_valid and local.v_z_valid)
            or not all(isfinite(v) for v in (local.x, local.y, local.z, local.vx, local.vy, local.vz))
            or (local.xy_reset_counter, local.z_reset_counter) != self.reset_counters
        ):
            self.request_land('Globaler Offboard-Stream oder PX4-Positionsreferenz ist ungültig.')
            return

        now = self.sim_seconds()
        if self.phase == 'offboard_warmup':
            if not self.stream():
                return
            self.warmup_samples += 1
            if now >= self.deadline and self.warmup_samples >= 12:
                self.phase = 'offboard_switch'
                self.deadline = now + 6.0
                self.send(SET_MODE, param1=1.0, param2=6.0)
        elif self.phase == 'offboard_switch':
            if not self.stream():
                return
            if status.nav_state == OFFBOARD:
                self.phase = 'route'
                self.last_step = now
                self.set_leg_deadline(now)
            elif now >= self.deadline:
                self.request_land('PX4 hat den Offboard-Modus nicht bestätigt.')
        elif self.phase == 'freeze_map':
            if not self.stream():
                return
            self.draw(local)
            self.wait_for_map_freeze(now, (local.x, local.y))
        else:
            self.follow(local, now)

    def set_leg_deadline(self, now):
        """Allow time based on the length of the next path segment."""
        goal = self.goals[self.segment]
        self.deadline = now + max(15.0, 10.0 + 3.0 * dist(self.command_xy, goal) / SPEED_MPS)
        self.measurement_arrived_ns = None
        self.measurement_deadline = 0.0
        north, east = goal
        origin = self.flight_map_origin
        latitude, longitude = map_to_geographic(origin.latitude_deg, origin.longitude_deg, east, north)
        self.get_logger().info(
            f'GNSS-Wegpunkt {self.segment + 1}/{len(self.goals)}: '
            f'{latitude:.8f}°, {longitude:.8f}°.'
        )

    def follow(self, local, now):
        """Apply LiDAR altitude and corridor checks before advancing a setpoint."""
        actual = (local.x, local.y)
        pose = (local.y, local.x, -local.z)
        goal = self.goals[self.segment]
        dt = min(max(now - self.last_step, 0.0), 0.2)
        self.last_step = now
        self.highest_up = max(self.highest_up, min(self.max_up, self.command_up, pose[2]))
        side, ceiling, surface = self.lidar.snapshot(now)
        if not self.motion_ready(pose, actual, goal, side, ceiling, surface, now, dt):
            self.stream()
            self.draw(local)
            return
        if now >= self.deadline:
            reason = f'Wegpunkt {self.segment + 1} nicht rechtzeitig erreicht.'
            if self.motion != 'return':
                self.return_after_freeze(now, actual, reason)
            else:
                # The route home is blocked. Hold and retry its safety checks.
                self.hold_position(actual, now, reason)
                self.stream()
            return
        self.hold_reason = None
        height_error = abs(pose[2] - self.command_up)
        step = SPEED_MPS * dt
        if self.motion in ('survey', 'inspection'):
            step *= self.roof_speed_scale
        remaining = dist(self.command_xy, goal)
        if height_error <= 0.45 and dist(actual, self.command_xy) <= 0.85:
            if remaining <= step:
                self.command_xy = goal
            else:
                self.command_xy = tuple(
                    start + (end - start) * step / remaining
                    for start, end in zip(self.command_xy, goal)
                )
        if not self.stream():
            return
        self.draw(local)

        arrived = (
            self.command_xy == goal and dist(actual, goal) <= 0.30 and height_error <= 0.30
            and hypot(local.vx, local.vy) <= 0.35 and abs(local.vz) <= 0.35
        )
        if not arrived:
            self.arrived_since = None
            self.measurement_arrived_ns = None
        elif self.arrived_since is None:
            self.arrived_since = now
        elif now - self.arrived_since >= 0.3:
            if self.motion == 'inspection' and not self.wait_for_thermal_measurement(now):
                return
            if self.motion != 'return':
                self.breadcrumbs.append(goal)
            self.segment += 1
            self.arrived_since = None
            if self.motion == 'approach':
                self.motion = 'survey'
                self.publish_mission_phase(MissionContext.SURVEY)
                self.get_logger().info('Erster Dachwegpunkt erreicht. Kartierung aktiv.')
                self.roof_search_started = now
                self.roof_search_origin = actual
                self.get_logger().info('Am Dach. Suche gültige Abwärtsmessung für 4 m Dachabstand.')
            if self.segment == len(self.goals):
                if self.motion == 'return':
                    self.get_logger().info('Rückflug vollständig.')
                    self.request_land(self.return_error)
                elif self.motion == 'inspection':
                    self.finish_inspection(now, actual)
                elif self.roof_up is None:
                    self.return_after_freeze(now, actual, 'Keine gültige Dachmessung auf der Erkundungsroute.')
                else:
                    self.begin_map_freeze(now)
            else:
                self.set_leg_deadline(now)

    def hold_position(self, actual, now, reason, *, hold_up=None):
        """Freeze horizontal motion without stopping Offboard streaming."""
        if self.hold_reason != reason:
            self.hold_reason = reason
            self.hold_since = now
            self.command_xy = actual
            if hold_up is not None:
                self.command_up = hold_up
            self.get_logger().info(reason)
        self.arrived_since = None
        self.measurement_arrived_ns = None
        self.deadline = max(self.deadline, now + 5.0)
        return now - self.hold_since

    def change_height(self, target, pose, ceiling, dt):
        """Move the vertical setpoint gradually, checking the corridor before rising."""
        up = pose[2]
        target = min(target, self.max_up)
        if target > self.command_up and (
            ceiling is None or ceiling_blocked(ceiling, pose, min(1.0, max(0.25, target - up)))
        ):
            self.command_up = up
            return False
        difference = target - self.command_up
        if abs(up - self.command_up) < 0.45 or difference * (self.command_up - up) < 0:
            step = VERTICAL_SPEED_MPS * dt
            self.command_up += max(-step, min(step, difference))
        return True

    def motion_ready(self, pose, actual, goal, side, ceiling, surface, now, dt):
        """Return whether horizontal movement is currently permitted."""
        if side is None:
            elapsed = self.hold_position(
                actual, now, 'Halteposition: Rundum-LiDAR fehlt.', hold_up=pose[2]
            )
            if elapsed >= SENSOR_WAIT_S and self.motion != 'return':
                self.return_after_freeze(now, actual, 'Keine aktuelle Hindernismessung.')
            return False

        blocked = forward_blocked(side, pose, goal)
        if self.motion == 'return' and self.direct_return and blocked:
            self.hold_position(
                actual, now, 'Direkter Rückweg blockiert. Kehre auf den abgeflogenen Weg zurück.',
                hold_up=pose[2],
            )
            self.retrace_return(actual, now)
            return False
        if self.motion in ('survey', 'inspection'):
            if blocked:
                elapsed = self.hold_position(
                    actual, now, 'Halteposition: Hindernis auf der Dachbahn.', hold_up=pose[2]
                )
                if elapsed >= SENSOR_WAIT_S:
                    self.return_after_freeze(now, actual, 'Dachbahn blockiert.')
                return False
            return self.track_roof(pose, actual, ceiling, surface, now, dt)
        if not self.clear_corridor(pose, actual, side, ceiling, blocked, now, dt):
            return False
        if self.motion == 'return' and pose[2] < self.highest_up - 0.30:
            if self.change_height(self.highest_up, pose, ceiling, dt):
                reason = 'Steige vor dem Rückflug auf die bereits geflogene Höhe.'
            else:
                reason = 'Rückflug gehalten: Steigweg blockiert oder Aufwärtsmessung fehlt.'
            self.hold_position(actual, now, reason)
            return False
        return True

    def clear_corridor(self, pose, actual, side, ceiling, blocked, now, dt):
        """Climb in place at an obstacle and wait for three distinct clear scans."""
        obstacle_hold = 'Halteposition: Hindernis voraus. Prüfe den Steigweg.'
        if blocked:
            self.avoiding_obstacle = True
            elapsed = self.hold_position(actual, now, obstacle_hold)
            self.clear_count = 0
            self.clear_stamp = side.stamp
            if elapsed >= OBSTACLE_WAIT_S or pose[2] >= self.max_up - 0.30:
                self.command_up = pose[2]
                if self.motion != 'return':
                    self.return_after_freeze(now, actual, 'Anflug blockiert. Steigweg oder Höhenlimit erreicht.')
            else:
                self.change_height(self.max_up, pose, ceiling, dt)
            return False
        if not self.avoiding_obstacle:
            return True
        self.hold_position(actual, now, obstacle_hold)
        if side.stamp != self.clear_stamp:
            self.clear_stamp = side.stamp
            self.clear_count += 1
        if self.clear_count >= 3 and abs(pose[2] - self.command_up) < 0.30:
            self.avoiding_obstacle = False
            self.get_logger().info('Korridor frei. Setze den Flug fort.')
            return True
        return False

    def confirm_roof_step(self, surface):
        """Require distinct agreeing returns before switching roof surfaces."""
        candidate = self.roof_step_candidate
        if candidate is not None and surface.stamp <= candidate.stamp:
            return False
        if (
            candidate is None or surface.stamp - candidate.stamp > MAX_SAMPLE_AGE_S
            or abs(surface.up - candidate.up) > ROOF_STEP_AGREEMENT_M
        ):
            self.roof_step_samples = 0
        self.roof_step_candidate = surface
        self.roof_step_samples += 1
        return self.roof_step_samples >= ROOF_STEP_SAMPLES

    def track_roof(self, pose, actual, ceiling, surface, now, dt):
        """Follow a plausible roof surface and reject off-roof returns."""
        on_roof = (
            surface is not None
            and abs(surface.center_up - self.roof_reference) <= 1.25
            and abs(surface.up - self.roof_reference) <= 1.25
            and surface.up + ROOF_CLEARANCE_M <= self.max_up
        )
        surface_step = (
            on_roof and self.roof_up is not None
            and abs(surface.up - self.roof_up) > ROOF_STEP_THRESHOLD_M
        )
        if not surface_step:
            self.roof_step_candidate = None
            self.roof_step_samples = 0
        if not on_roof or (surface_step and not self.confirm_roof_step(surface)):
            if self.roof_up is None and (
                now - self.roof_search_started < ROOF_ACQUISITION_S
                and dist(actual, self.roof_search_origin) < 2.5
            ):
                # Enter the near edge at the already checked approach height.
                return True
            elapsed = self.hold_position(
                actual, now, 'Halteposition: Dachmessung fehlt oder ist ungültig.', hold_up=pose[2]
            )
            if elapsed >= SENSOR_WAIT_S:
                self.return_after_freeze(now, actual, 'Kein stabiler Dachabstand. Dachflug beendet.')
            return False
        if surface.stamp != self.roof_stamp:
            if self.roof_up is None:
                self.roof_up = surface.up
                self.get_logger().info('Dach erkannt. Regle auf 4 m Abstand.')
            elif surface_step:
                self.roof_up = surface.up
                self.get_logger().info(f'Neue Dachoberflaeche bestaetigt: {surface.up:.2f} m.')
            else:
                self.roof_up += 0.35 * (surface.up - self.roof_up)
            self.roof_stamp = surface.stamp
        target = self.roof_up + ROOF_CLEARANCE_M
        error = abs(pose[2] - target)
        # Keep a stable setpoint for small fluctuations. Follow sustained slopes
        # along the nearest edge of the band without accumulating altitude drift.
        setpoint = max(target - ROOF_DEADBAND_M,
                       min(self.command_up, target + ROOF_DEADBAND_M))
        if not self.change_height(setpoint, pose, ceiling, dt):
            elapsed = self.hold_position(actual, now, 'Halteposition: Steigweg am Dach nicht frei.')
            if elapsed >= SENSOR_WAIT_S:
                self.return_after_freeze(now, actual, 'Dachabstand konnte nicht erreicht werden.')
            return False
        # Brake progressively before the existing stop threshold. After a stop,
        # wait for a smaller error so noisy scans cannot toggle motion each tick.
        limit = ROOF_RESUME_M if self.roof_waiting else ROOF_TRACK_TOLERANCE_M
        self.roof_waiting = error > limit
        if self.roof_waiting:
            self.hold_position(actual, now, 'Halteposition: Regle Dachabstand auf 4 m ein.')
            return False
        fraction = (error - ROOF_SLOWDOWN_M) / (ROOF_TRACK_TOLERANCE_M - ROOF_SLOWDOWN_M)
        self.roof_speed_scale = 1.0 - 0.8 * max(0.0, min(1.0, fraction))
        return True

    def draw(self, local):
        """Display the actual flight trace in RViz in addition to the height."""
        height = None if self.command_up is None else self.command_up + self.origin[2]
        super().draw(local, target_height=height)
        if not self.trace_enabled:
            return
        point = (local.y, local.x, -local.z)
        if not self.trace or dist(self.trace[-1], point) >= 0.15:
            self.trace.append(point)
            self.publish_trace()

    def publish_trace(self):
        """Replace or delete just this flight's line on the shared preview topic."""
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.ns = 'sitl_flown_trace'
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD if len(self.trace) > 1 else Marker.DELETE
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.07
        marker.color.r, marker.color.g, marker.color.a = (1.0, 0.25, 1.0)
        marker.points = [Point(x=x, y=y, z=z) for x, y, z in self.trace]
        self.trace_publisher.publish(MarkerArray(markers=[marker]))


def main(args=None):
    """Run the flight node in the Ubuntu simulator."""
    rclpy.init(args=args)
    node = SurveyFlight()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.global_setpoints.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
