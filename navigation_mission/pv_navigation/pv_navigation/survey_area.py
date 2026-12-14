"""Validate RViz clicks, generate Fields2Cover swaths and publish the reviewed route."""

from math import atan2, cos, dist, isfinite, sin

import fields2cover as f2c
import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from pv_navigation.gnss_coordinates import current_gnss_fix, map_to_geographic
from pv_navigation.map_origin import MapOriginTracker
from pv_navigation.survey_flight_preview import SurveyFlightPreview
from pv_navigation.survey_geometry import polygon_area
from pv_navigation.survey_route import inset_track, plan_route


# Bahnbreite für die RViz-Vorschau. Später ergibt sich der Wert
# aus dem Kamerasichtfeld und der gewünschten Bildüberlappung.
PREVIEW_SPACING_M = 1.0


def fields2cover_tracks(vertices):
    """Berechnet mit Fields2Cover Ost-West-Bahnen im Dachumriss."""
    # Fields2Cover erwartet einen geschlossenen Ring. Der erste Punkt
    # wird deshalb beim Aufbau des Polygons am Ende wiederholt.
    ring = f2c.LinearRing()
    for x, y in [*vertices, vertices[0]]:
        ring.addPoint(f2c.Point(x, y))

    area = f2c.Cell()
    area.addRing(ring)

    # Ein Winkel von 0 Radiant richtet die Bahnen an der x-Achse aus.
    planner = f2c.SG_BruteForce()
    swaths = planner.generateSwaths(0.0, PREVIEW_SPACING_M, area)

    # Für die RViz-Vorschau speichern wir Anfang und Ende jeder Bahn.
    tracks = []
    for index in range(swaths.size()):
        path = swaths.at(index).getPath()
        if path.size() < 2 or path.length() <= 0.0:
            continue

        last = path.size() - 1
        start = (path.getX(0), path.getY(0))
        end = (path.getX(last), path.getY(last))
        tracks.append(inset_track(start, end))

    if not tracks:
        raise ValueError('Fields2Cover hat für diese Fläche keine Bahnen erzeugt.')

    return tracks


class SurveyArea(Node):
    """Sammelt RViz-Klicks und zeigt den Umriss mit den berechneten Bahnen."""

    def __init__(self):
        super().__init__('survey_area')
        self.points = []
        self.tracks = []
        self.route = []
        self.connections = []
        self.confirmed = False
        self.declare_parameter('gnss_clicks', True)
        self.map_origin_tracker = MapOriginTracker(self)
        self.selection_origin = None
        self.geographic_labels = []
        self.label_count = 0
        self.fix = None
        self.gnss_subscription = self.create_subscription(
            NavSatFix, '/pv/gnss/fix', self.on_fix, qos_profile_sensor_data
        )

        self.preview = self.create_publisher(
            MarkerArray,
            '/pv/navigation/survey_preview',
            10,
        )
        self.path = self.create_publisher(
            Path,
            '/pv/navigation/survey_path',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.clicks = self.create_subscription(
            PointStamped,
            '/clicked_point',
            self.on_click,
            10,
        )
        self.confirm = self.create_service(
            Trigger,
            '/pv/navigation/confirm_survey_area',
            self.confirm_area,
        )
        self.reset = self.create_service(
            Trigger,
            '/pv/navigation/clear_survey_area',
            self.clear_area,
        )

        self.get_logger().info(
            'Bereit für Eckpunkte aus RViz (Publish Point). Bahnplaner: Fields2Cover.'
        )

    def on_fix(self, message):
        """Keep the latest GNSS sample for georeferencing RViz selections."""
        self.fix = message

    def gnss_selection_error(self):
        """Check that current GNSS data and the selected map frame agree."""
        enabled = self.get_parameter('gnss_clicks').value
        if self.points and enabled != (self.selection_origin is not None):
            return 'Zum Wechsel der Auswahlart zuerst die aktuelle Fläche löschen.'
        if not enabled:
            return ''

        origin = self.map_origin_tracker.origin
        if origin is None or (
            self.selection_origin is not None and origin != self.selection_origin
        ):
            return 'PX4-Kartenursprung fehlt oder hat sich geändert. Auswahl gegebenenfalls löschen.'

        if current_gnss_fix(
            self.fix, self.get_clock().now().nanoseconds, origin.reference_time_us
        ):
            return ''
        return 'Warte auf einen aktuellen GNSS-Fix im selben Zeitbezug wie PX4.'

    def on_click(self, message):
        """Übernimmt einen angeklickten Punkt im Kartenkoordinatensystem."""
        if self.confirmed:
            self.get_logger().info(
                'Die Fläche ist bestätigt. Für eine neue Auswahl zuerst löschen.'
            )
            return

        point = message.point
        if message.header.frame_id != 'map':
            self.get_logger().warning(
                'RViz Fixed Frame muss für die Flächenauswahl map sein.'
            )
            return

        if not all(isfinite(value) for value in (point.x, point.y, point.z)):
            self.get_logger().warning('Der angeklickte Punkt ist ungültig.')
            return

        error = self.gnss_selection_error()
        if error:
            self.get_logger().warning(error)
            return

        if self.get_parameter('gnss_clicks').value:
            origin = self.map_origin_tracker.origin
            try:
                latitude, longitude = map_to_geographic(
                    origin.latitude_deg, origin.longitude_deg, point.x, point.y
                )
            except ValueError as error:
                self.get_logger().warning(str(error))
                return
            self.selection_origin = origin
            label = f'{latitude:.8f}°, {longitude:.8f}°'
            self.geographic_labels.append(label)
            self.get_logger().info(f'GNSS-Eckpunkt {len(self.geographic_labels)}: {label}')

        self.points.append(point)
        self.publish_preview()
        self.get_logger().info(
            f'Eckpunkt {len(self.points)}: x={point.x:.2f} m, y={point.y:.2f} m'
        )

    def confirm_area(self, request, response):
        """Prüft den Umriss, berechnet die Bahnen und bestätigt die Auswahl."""
        error = self.gnss_selection_error()
        if error:
            response.message = error
            return response

        # Die horizontale Suchfläche wird aus x und y bestimmt.
        # Die Höhe der Klickpunkte bleibt für die Darstellung erhalten.
        vertices = [(point.x, point.y) for point in self.points]

        try:
            area_m2 = polygon_area(vertices)
            tracks = fields2cover_tracks(vertices)
            route, directed_tracks, connections = plan_route(vertices, tracks)
        except (ValueError, RuntimeError) as error:
            response.success = False
            response.message = str(error)
            return response

        # Die Auswahl erst sperren, wenn Prüfung und Planung erfolgreich waren.
        self.tracks = directed_tracks
        self.route = route
        self.connections = connections
        self.confirmed = True
        self.publish_preview()
        self.publish_path()

        response.success = True
        response.message = (
            f'{len(vertices)} Eckpunkte, Fläche: {area_m2:.2f} m², '
            f'{len(tracks)} Bahnabschnitte von Fields2Cover, '
            f'Route mit {len(route)} Wegpunkten'
        )
        self.get_logger().info(response.message)
        return response

    def clear_area(self, request, response):
        """Löscht die Auswahl und gibt sie für neue Klicks frei."""
        self.selection_origin = None
        self.geographic_labels.clear()
        self.points.clear()
        self.tracks.clear()
        self.route.clear()
        self.connections.clear()
        self.confirmed = False
        self.publish_preview()
        self.publish_path()

        response.success = True
        response.message = 'Flächenauswahl gelöscht.'
        return response

    def publish_preview(self):
        """Zeichnet die gelben Eckpunkte, den Umriss und die grünen Bahnen."""
        corners = self.make_marker(0, Marker.SPHERE_LIST)
        outline = self.make_marker(1, Marker.LINE_STRIP)
        lanes = self.make_marker(2, Marker.LINE_LIST)

        # Die gelbe Vorschau etwas anheben, damit sie über der Fläche
        # sichtbar ist. Die gespeicherten Klickpunkte bleiben unverändert.
        raised_points = [
            Point(x=point.x, y=point.y, z=point.z + 0.05)
            for point in self.points
        ]

        corners.scale.x = corners.scale.y = corners.scale.z = 0.18
        corners.points = raised_points
        corners.action = Marker.ADD if raised_points else Marker.DELETE

        outline.scale.x = 0.05
        outline.points = list(raised_points)
        if len(raised_points) >= 3:
            outline.points.append(raised_points[0])
        outline.action = Marker.ADD if len(raised_points) >= 2 else Marker.DELETE

        lanes.scale.x = 0.07
        lanes.color.r = 0.25
        lanes.color.g = 1.0
        lanes.color.b = 0.35
        lanes.action = Marker.ADD if self.tracks else Marker.DELETE

        preview_height = max((point.z for point in self.points), default=0.0) + 0.10
        if self.tracks:
            lanes.points = [
                Point(x=x, y=y, z=preview_height)
                for start, end in self.tracks
                for x, y in (start, end)
            ]

        self.preview.publish(MarkerArray(
            markers=[
                corners, outline, lanes, *self.route_markers(preview_height),
                *self.gnss_markers(),
            ]
        ))

    def gnss_markers(self):
        """Show latitude/longitude alongside the selected corners in RViz."""
        markers = []
        for index, (point, label) in enumerate(zip(self.points, self.geographic_labels)):
            marker = self.make_marker(index, Marker.TEXT_VIEW_FACING)
            marker.ns = 'survey_gnss'
            marker.text = label
            marker.scale.z = 0.22
            marker.pose.position = Point(x=point.x, y=point.y, z=point.z + 0.4)
            marker.action = Marker.ADD
            markers.append(marker)
        for index in range(len(self.geographic_labels), self.label_count):
            marker = self.make_marker(index, Marker.TEXT_VIEW_FACING)
            marker.ns = 'survey_gnss'
            marker.action = Marker.DELETE
            markers.append(marker)
        self.label_count = len(self.geographic_labels)
        return markers

    def route_markers(self, height):
        """Zeigt Verbindungen, Richtungspfeile und Start/Ziel in RViz."""
        links = self.make_marker(3, Marker.LINE_LIST)
        links.scale.x = 0.055
        links.color.r, links.color.g, links.color.b = (1.0, 0.45, 0.10)
        links.action = Marker.ADD if self.connections else Marker.DELETE
        for line in self.connections:
            for start, end in zip(line, line[1:]):
                links.points.extend(Point(x=x, y=y, z=height) for x, y in (start, end))

        arrows = self.make_marker(4, Marker.LINE_LIST)
        arrows.scale.x = 0.055
        arrows.color.r, arrows.color.g, arrows.color.b = (0.45, 0.95, 1.0)
        arrows.action = Marker.ADD if self.tracks else Marker.DELETE
        for start, end in self.tracks:
            length = dist(start, end)
            if length == 0.0:
                continue
            ux, uy = (end[0] - start[0]) / length, (end[1] - start[1]) / length
            x, y = start[0] + 0.65 * length * ux, start[1] + 0.65 * length * uy
            size = min(0.30, 0.25 * length)
            tip = Point(x=x, y=y, z=height)
            for side in (-0.6, 0.6):
                wing = Point(
                    x=x - size * ux - side * size * uy,
                    y=y - size * uy + side * size * ux,
                    z=height,
                )
                arrows.points.extend((tip, wing))

        start = self.make_marker(5, Marker.SPHERE)
        finish = self.make_marker(6, Marker.SPHERE)
        for marker in (start, finish):
            marker.scale.x = marker.scale.y = marker.scale.z = 0.35
            marker.action = Marker.ADD if self.route else Marker.DELETE
        if self.route:
            start.color.r, start.color.g, start.color.b = (0.20, 0.85, 1.0)
            finish.color.r, finish.color.g, finish.color.b = (1.0, 0.25, 0.65)
            start.pose.position = Point(x=self.route[0][0], y=self.route[0][1], z=height)
            finish.pose.position = Point(x=self.route[-1][0], y=self.route[-1][1], z=height)
        return [links, arrows, start, finish]

    def publish_path(self):
        """Veröffentlicht die Vorschau-Route als Path im Kartenrahmen."""
        message = Path()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()

        if self.route:
            # Die Vorschauhöhe ist keine Sollflughöhe.
            height = max(point.z for point in self.points) + 0.10
            yaw = 0.0
            for index, (x, y) in enumerate(self.route):
                if index + 1 < len(self.route):
                    next_x, next_y = self.route[index + 1]
                    yaw = atan2(next_y - y, next_x - x)
                pose = PoseStamped()
                pose.header = message.header
                pose.pose.position = Point(x=x, y=y, z=height)
                pose.pose.orientation.z = sin(yaw / 2.0)
                pose.pose.orientation.w = cos(yaw / 2.0)
                message.poses.append(pose)

        self.path.publish(message)

    def make_marker(self, marker_id, marker_type):
        """Erzeugt einen Marker im Koordinatensystem der RViz-Klicks."""
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.ns = 'survey_area'
        marker.id = marker_id
        marker.type = marker_type
        marker.pose.orientation.w = 1.0
        marker.color.r = 1.0
        marker.color.g = 0.8
        marker.color.a = 1.0
        return marker


def main(args=None):
    """Startet den Knoten und gibt beim Beenden seine Ressourcen frei."""
    rclpy.init(args=args)
    executor = SingleThreadedExecutor()
    node = SurveyArea()
    executor.add_node(node)
    preview = None

    try:
        preview = SurveyFlightPreview(
            namespace=node.get_namespace(),
            use_global_arguments=False,
            parameter_overrides=[
                Parameter('use_sim_time', value=node.get_parameter('use_sim_time').value),
            ],
        )
        executor.add_node(preview)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if preview is not None:
            preview.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
