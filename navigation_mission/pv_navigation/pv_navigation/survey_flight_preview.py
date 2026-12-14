#!/usr/bin/env python3
"""Preview a takeoff, approach and survey path in the ROS map frame."""

from math import atan2, cos, isfinite, sin
from time import monotonic

from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray


def flight_points(origin, route, climb_m, clearance_m):
    """Lift off vertically, approach at constant height and follow the route."""
    if not isfinite(climb_m) or climb_m <= 0.0:
        raise ValueError('climb_m muss positiv und endlich sein.')
    if not isfinite(clearance_m) or clearance_m <= 0.0:
        raise ValueError('clearance_m muss positiv und endlich sein.')
    if len(route) < 2 or not all(isfinite(value) for point in route for value in point):
        raise ValueError('Die Bahnroute braucht mindestens zwei gültige Wegpunkte.')
    if not all(isfinite(value) for value in origin):
        raise ValueError('Die aktuelle Drohnenposition ist ungültig.')

    height = max(origin[2] + climb_m, max(z for _, _, z in route) + clearance_m)
    if not isfinite(height):
        raise ValueError('Die berechnete Vorschauhöhe ist ungültig.')
    points = [origin, (origin[0], origin[1], height)]
    for x, y, _ in route:
        point = (x, y, height)
        if point != points[-1]:
            points.append(point)
    return points


class SurveyFlightPreview(Node):
    """Publish a fixed preview on request using recent odometry."""

    def __init__(self, **node_options):
        super().__init__('survey_flight_preview', **node_options)
        self.declare_parameter('climb_m', 3.0)
        self.declare_parameter('clearance_m', 4.0)
        self.route = []
        self.origin = None
        self.odom_received = None
        self.preview_points = []
        self.preview_pending = False
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path = self.create_publisher(Path, '/pv/navigation/flight_preview', retained)
        self.markers = self.create_publisher(MarkerArray, '/pv/navigation/survey_preview', 10)
        self.create_subscription(Path, '/pv/navigation/survey_path', self.on_route, retained)
        self.create_subscription(
            Odometry, '/pv/drone/odometry', self.on_odometry, qos_profile_sensor_data
        )
        self.create_service(Trigger, '/pv/navigation/preview_survey_flight', self.preview)
        self.create_timer(0.5, self.refresh_markers, clock=self.get_clock())
        self.get_logger().info('Automatische Flugvorschau bereit.')

    def on_route(self, message):
        """Discard an active preview when the selected route changes."""
        route = []
        if message.header.frame_id == 'map':
            for pose in message.poses:
                position = pose.pose.position
                route.append((position.x, position.y, position.z))
        if route == self.route:
            return
        self.route = route
        self.preview_points = []
        self.preview_pending = bool(route)

        if self.preview_pending and self.has_fresh_odometry():
            self.publish_pending_preview()
        else:
            self.publish_path()
            self.refresh_markers()
            if self.preview_pending:
                self.get_logger().info('Bahnroute erhalten. Warte auf aktuelle Odometrie.')

    def on_odometry(self, message):
        """Record the latest valid position in the map frame."""
        position = message.pose.pose.position
        origin = (position.x, position.y, position.z)
        self.origin = None
        if message.header.frame_id == 'map' and all(isfinite(value) for value in origin):
            self.origin = origin
            self.odom_received = monotonic()
            if self.preview_pending:
                self.publish_pending_preview()

    def has_fresh_odometry(self):
        """Require a recent position in the map frame."""
        return self.origin is not None and monotonic() - self.odom_received <= 2.0

    def publish_pending_preview(self):
        """Publish once as soon as the route and odometry are available."""
        self.preview_pending = False
        try:
            self.get_logger().info(self.update_preview())
        except ValueError as error:
            self.publish_path()
            self.refresh_markers()
            self.get_logger().warning(str(error))

    def preview(self, request, response):
        """Refresh the preview on explicit service request."""
        try:
            response.message = self.update_preview()
            response.success = True
        except ValueError as error:
            response.success = False
            response.message = str(error)
        return response

    def update_preview(self):
        """Snapshot the latest position and publish the flight preview."""
        if not self.has_fresh_odometry():
            raise ValueError('Keine aktuelle Odometrie im Kartenrahmen map.')
        self.preview_points = flight_points(
            self.origin,
            self.route,
            self.get_parameter('climb_m').value,
            self.get_parameter('clearance_m').value,
        )
        self.preview_pending = False
        self.publish_path()
        self.refresh_markers()
        return (
            f'{len(self.preview_points)} Punkte inklusive Start und Steigflug, '
            f'Routenreferenz z={max(z for _, _, z in self.route):.2f} m, '
            f'Vorschauhöhe z={self.preview_points[-1][2]:.2f} m im map-Frame.'
        )

    def publish_path(self):
        """Publish the preview path with heading along horizontal segments."""
        message = Path()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        yaw = 0.0
        for index, (x, y, z) in enumerate(self.preview_points):
            if index + 1 < len(self.preview_points):
                next_x, next_y, _ = self.preview_points[index + 1]
                if (x, y) != (next_x, next_y):
                    yaw = atan2(next_y - y, next_x - x)
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position = Point(x=x, y=y, z=z)
            pose.pose.orientation.z = sin(yaw / 2.0)
            pose.pose.orientation.w = cos(yaw / 2.0)
            message.poses.append(pose)
        self.path.publish(message)

    def refresh_markers(self):
        """Show the flight preview alongside the existing survey markers."""
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.ns = 'survey_flight_preview'
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD if self.preview_points else Marker.DELETE
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.11
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = (0.20, 0.70, 1.0, 0.85)
        points = self.preview_points.copy()
        if points:
            # Mirror the controller's return and landing in RViz only.
            origin, above_origin = points[:2]
            if points[-1] != above_origin:
                points.append(above_origin)
            points.append(origin)
        marker.points = [Point(x=x, y=y, z=z) for x, y, z in points]
        self.markers.publish(MarkerArray(markers=[marker]))


def main(args=None):
    """Run the preview node."""
    rclpy.init(args=args)
    node = SurveyFlightPreview()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
