"""ROS 2 action adapter for the existing single-threaded SITL flight loop."""

from json import dumps
from math import isfinite
from time import monotonic

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from pv_interfaces.action import InspectHouse
from pv_interfaces.msg import MissionContext as Phase, ModuleMeasurement
from pv_navigation.gnss_coordinates import map_to_geographic
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.task import Future
from std_srvs.srv import Trigger

ACTION = '/pv/mission/inspect_house'


def goal_fields(house, origin, preview, clearance):
    """Describe the approved track envelope, including a 25 cm margin per side."""
    if origin is None or len(preview) < 4:
        raise ValueError('Kartenursprung oder bestätigte Route fehlt.')
    east, north, _ = zip(*preview[2:])
    lat, lon = map_to_geographic(
        origin.latitude_deg, origin.longitude_deg,
        (max(east) + min(east)) / 2, (max(north) + min(north)) / 2,
    )
    return dict(
        house_id=house, target_latitude_deg=lat, target_longitude_deg=lon,
        search_size_east_m=max(east) - min(east) + 0.5,
        search_size_north_m=max(north) - min(north) + 0.5,
        survey_height_above_home_m=preview[1][2] - preview[0][2],
        inspection_standoff_m=clearance,
    )


def matches(goal, fields):
    """Only allow the route actually reviewed in RViz, including its height."""
    if (goal.house_id != fields['house_id'] or not goal.house_id
            or not -90 <= goal.target_latitude_deg <= 90
            or not -180 <= goal.target_longitude_deg <= 180):
        return False
    for name, expected in fields.items():
        if name == 'house_id':
            continue
        value = getattr(goal, name)
        tolerance = 1e-7 if name.endswith('_deg') else 0.01
        if not isfinite(value) or not isfinite(expected) or abs(value - expected) > tolerance:
            return False
        if name.endswith('_m') and value <= 0:
            return False
    return True


class MissionAction:
    """Reserve one mission and resolve its result from flight callbacks."""

    def __init__(self, node):
        self.node = node
        self.reserved = False
        self.handle = None
        self.done = None
        self.last_command = ''
        self.diagnostics = node.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.server = ActionServer(
            node, InspectHouse, ACTION, execute_callback=self.execute,
            goal_callback=self.accept, cancel_callback=self.cancel,
        )
        self.timer = node.create_timer(1.0, self.update, clock=node.steady_clock)

    def accept(self, goal):
        """Validate the proposed action against the confirmed preview before reserving the node."""
        if self.reserved or self.node.phase != 'idle':
            return GoalResponse.REJECT
        check = self.node.prepare(Trigger.Response(), goal, check_only=True)
        if not check.success:
            self.node.get_logger().warning(check.message)
            return GoalResponse.REJECT
        self.reserved = True
        self.plan = tuple(self.node.preview)
        return GoalResponse.ACCEPT

    def cancel(self, handle):
        """Record the cancellation request for processing by the flight controller."""
        if self.reserved and (self.done is None or not self.done.done()):
            return CancelResponse.ACCEPT
        return CancelResponse.REJECT

    async def execute(self, handle):
        """Associate the accepted goal with a mission UUID and await the terminal flight result."""
        self.handle = handle
        self.done = Future()
        self.progress = 0.0
        self.cancel_sent = False
        try:
            if handle.is_cancel_requested:
                handle.canceled()
                return InspectHouse.Result(message='Vor dem Start abgebrochen.')
            if tuple(self.node.preview) != self.plan:
                handle.abort()
                return InspectHouse.Result(message='Vorschau geändert.')
            response = self.node.prepare(Trigger.Response(), handle.request)
            if not response.success:
                handle.abort()
                return InspectHouse.Result(message=response.message)
            self.mission_id = self.node.mission_context.mission_id
            self.feedback()
            result, landed = await self.done
            if handle.is_cancel_requested and landed:
                handle.canceled()
            elif result.success:
                handle.succeed()
            else:
                handle.abort()
            return result
        finally:
            self.handle = self.done = None
            self.reserved = False

    def feedback(self):
        """Report progress across both passes without moving the progress bar backwards."""
        n = self.node
        if self.handle is None or self.done.done() or n.mission_context is None:
            return
        phase = n.mission_context.phase
        fraction = min(1.0, n.segment / max(1, len(n.goals)))
        step = {Phase.SURVEY: 0.45 * fraction, Phase.PLANNING: 0.45,
                Phase.INSPECTION: 0.5 + 0.4 * fraction, Phase.RETURNING: 0.9,
                Phase.FINISHED: 1.0}.get(phase, 0.0)
        self.progress = max(self.progress, step)
        self.handle.publish_feedback(InspectHouse.Feedback(
            mission_id=n.mission_context.mission_id, phase=phase, progress=self.progress,
            confirmed_modules=len(n.frozen_map.modules) if n.frozen_map else 0,
            measured_modules=len(n.measured_modules), message=n.hold_reason or n.phase,
        ))

    def update(self):
        """Publish action feedback and react to changes in the approved flight plan."""
        n = self.node
        if n.phase == 'idle' and n.preview and n.map_origin_tracker.origin:
            try:
                fields = n.action_fields()
            except ValueError:
                return
            command = f"ros2 action send_goal {ACTION} pv_interfaces/action/InspectHouse " \
                      f"'{dumps(dict(fields, thermal_enabled=True))}' --feedback"
            if command != self.last_command:
                n.get_logger().info('Optionaler Action-Start nach Prüfung der Vorschau: ' + command)
                self.last_command = command
        elif not n.preview:
            self.last_command = ''
        self.feedback()

    def poll_cancel(self):
        """Request landing for a pending cancellation without blocking the control loop."""
        if self.handle is None or self.done.done() or not self.handle.is_cancel_requested:
            return
        n = self.node
        if not self.cancel_sent:
            self.cancel_sent = True
            self.until = monotonic() + 60.0
            n.failure = 'Mission abgebrochen.'
            if n.phase != 'landing':
                n.request_land(n.failure)
        elif monotonic() >= self.until:
            n.finish('Abbruch: Landung und Disarm nicht bestätigt.')

    def complete(self, message, landed=False):
        """Resolve the action once and include the available map and measurement results."""
        if self.handle is None or self.done.done():
            return
        n = self.node
        success = landed and not n.failure and not self.handle.is_cancel_requested
        if not success:
            message = f'{message} Phase={n.phase}, {n.px4_state()}'
            diag = DiagnosticArray()
            diag.header.stamp = n.get_clock().now().to_msg()
            diag.status = [DiagnosticStatus(
                level=DiagnosticStatus.ERROR, name='pv_navigation/inspect_house',
                hardware_id='PX4 SITL', message=message)]
            self.diagnostics.publish(diag)
        result = InspectHouse.Result(mission_id=self.mission_id, success=success, message=message)
        if n.frozen_map is not None:
            result.module_map = n.frozen_map
        if n.thermal_enabled and n.frozen_map is not None:
            report = result.thermal_report
            report.header = n.report_header or n.frozen_map.header
            report.mission_id = self.mission_id
            report.module_map_revision = n.frozen_map.revision
            for module in n.frozen_map.modules:
                if module.id in n.measured_modules:
                    report.measurements.append(n.result_measurements[module.id])
                else:
                    report.measurements.append(ModuleMeasurement(
                        module_id=module.id, state=ModuleMeasurement.UNOBSERVED,
                        mean_temperature_c=float('nan'), max_temperature_c=float('nan'),
                        reason='Keine gültige Aufnahme ab Ankunft am Messpunkt.'))
        self.done.set_result((result, landed))
