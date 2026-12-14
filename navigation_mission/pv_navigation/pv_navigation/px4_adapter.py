"""Convert PX4 telemetry to ROS odometry, GNSS, diagnostics and the dynamic map transform."""

from math import hypot, isfinite, sqrt

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster

from pv_navigation.gnss import GnssPublisher
from pv_navigation.map_origin import MapOriginTracker

# Diese Matrizen beschreiben den Achsentausch für Welt und Drohne.
NED_TO_ENU = ((0, 1, 0), (1, 0, 0), (0, 0, -1))
FRD_TO_FLU = ((1, 0, 0), (0, -1, 0), (0, 0, -1))
UNKNOWN_VECTOR = (float('nan'),) * 3


def orientation_to_ros(quaternion):
    """Wandelt das PX4-Quaternion (w, x, y, z) nach ROS (x, y, z, w) um."""
    w, x, y, z = map(float, quaternion)
    norm = hypot(w, x, y, z)
    if not isfinite(norm) or norm < 1e-12:
        return None

    # Kombiniert NED → ENU für die Welt mit FRD → FLU für die Drohne.
    scale = 1.0 / (sqrt(2.0) * norm)
    return (
        (x + y) * scale,
        (x - y) * scale,
        (w - z) * scale,
        (w + z) * scale,
    )


def rotation_matrix(quaternion):
    """Erzeugt aus dem normierten Quaternion die Drehung base_link → map."""
    x, y, z, w = quaternion
    return (
        (1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)),
        (2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)),
        (2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)),
    )


def rotate_vector(matrix, vector):
    """Drückt einen Vektor in den Zielachsen der Drehmatrix aus."""
    vector = tuple(map(float, vector))
    if not all(map(isfinite, vector)):
        return UNKNOWN_VECTOR

    return tuple(
        sum(axis * value for axis, value in zip(row, vector))
        for row in matrix
    )


def set_covariance_block(covariance, offset, variances, rotation):
    """Schreibt einen gedrehten 3×3-Block in die ROS-6×6-Kovarianz."""
    variances = tuple(map(float, variances))
    known = all(isfinite(value) and value >= 0.0 for value in variances)

    # PX4 liefert hier Einzelvarianzen. Wir drehen die daraus gebildete
    # Diagonalmatrix mit R · C · Rᵀ. Fehlende Werte bleiben als NaN markiert.
    for i, row_i in enumerate(rotation):
        for j, row_j in enumerate(rotation):
            covariance[6 * (offset + i) + offset + j] = (
                sum(a * variance * b for a, variance, b in zip(
                    row_i, variances, row_j
                )) if known else float('nan')
            )


class Px4Adapter(Node):
    """Übersetzt PX4-Odometrie in ROS-Odometrie und die passende TF."""

    def __init__(self):
        super().__init__('px4_adapter')
        self.gnss = GnssPublisher(self)
        self.map_origin = MapOriginTracker(self)
        self.odom_publisher = self.create_publisher(
            Odometry, '/pv/drone/odometry', qos_profile_sensor_data
        )
        self.tf_broadcaster = TransformBroadcaster(self)
        self.odom_subscription = self.create_subscription(
            VehicleOdometry, '/fmu/out/vehicle_odometry',
            self.on_odometry, qos_profile_sensor_data,
        )

    def on_odometry(self, message):
        """Veröffentlicht aus einer gültigen PX4-Pose beide ROS-Ausgaben."""
        if not self.get_parameter('use_sim_time').value:
            self.get_logger().warning(
                'Starte den Adapter mit use_sim_time:=true.',
                throttle_duration_sec=2.0,
            )
            return

        # Warte auf die Gazebo-Uhr und verwende danach den Messzeitpunkt
        # aus PX4. PX4 liefert Mikrosekunden, ROS Sekunden und Nanosekunden.
        sample_us = int(message.timestamp_sample)
        if self.get_clock().now().nanoseconds == 0 or sample_us <= 0:
            return

        if message.pose_frame != VehicleOdometry.POSE_FRAME_NED:
            return

        position = rotate_vector(NED_TO_ENU, message.position)
        orientation = orientation_to_ros(message.q)
        if not all(map(isfinite, position)) or orientation is None:
            return

        odom = Odometry()
        odom.header.frame_id = 'map'
        odom.child_frame_id = 'base_link'
        seconds, microseconds = divmod(sample_us, 1_000_000)
        odom.header.stamp.sec = seconds
        odom.header.stamp.nanosec = microseconds * 1_000

        pose = odom.pose.pose
        pose.position.x, pose.position.y, pose.position.z = position
        pose.orientation.x, pose.orientation.y, pose.orientation.z, (
            pose.orientation.w
        ) = orientation

        # Pose und ihre Unsicherheit beziehen sich auf die Karte.
        map_from_body = rotation_matrix(orientation)
        set_covariance_block(
            odom.pose.covariance, 0, message.position_variance, NED_TO_ENU
        )
        body_variances = tuple(message.orientation_variance)
        set_covariance_block(
            odom.pose.covariance, 3, body_variances, map_from_body
        )

        self.fill_twist(odom, message, map_from_body)
        self.odom_publisher.publish(odom)

        # TF verwendet dieselbe Pose und exakt denselben Messzeitstempel.
        transform = TransformStamped()
        transform.header = odom.header
        transform.child_frame_id = odom.child_frame_id
        transform.transform.translation.x, transform.transform.translation.y, (
            transform.transform.translation.z
        ) = position
        transform.transform.rotation = pose.orientation
        self.tf_broadcaster.sendTransform(transform)

    def fill_twist(self, odom, message, map_from_body):
        """Drückt lineare und rotatorische Geschwindigkeit in base_link aus."""
        linear = UNKNOWN_VECTOR
        covariance = odom.twist.covariance

        if message.velocity_frame == VehicleOdometry.VELOCITY_FRAME_NED:
            body_from_map = tuple(zip(*map_from_body))
            # NED → ENU tauscht x/y und dreht z um. Die Spalten bilden
            # deshalb direkt die zusammengesetzte Drehung NED → base_link.
            body_from_ned = tuple(
                (y, x, -z) for x, y, z in body_from_map
            )
            linear = rotate_vector(body_from_ned, message.velocity)
            set_covariance_block(
                covariance, 0, message.velocity_variance, body_from_ned
            )
        elif message.velocity_frame == VehicleOdometry.VELOCITY_FRAME_BODY_FRD:
            linear = rotate_vector(FRD_TO_FLU, message.velocity)
            set_covariance_block(
                covariance, 0, message.velocity_variance, FRD_TO_FLU
            )
        else:
            set_covariance_block(covariance, 0, UNKNOWN_VECTOR, FRD_TO_FLU)

        angular = rotate_vector(FRD_TO_FLU, message.angular_velocity)
        twist = odom.twist.twist
        twist.linear.x, twist.linear.y, twist.linear.z = linear
        twist.angular.x, twist.angular.y, twist.angular.z = angular

        # VehicleOdometry enthält keine Varianzen für die Winkelgeschwindigkeit.
        set_covariance_block(covariance, 3, UNKNOWN_VECTOR, FRD_TO_FLU)


def main(args=None):
    """Startet den ROS-Knoten und gibt beim Beenden seine Ressourcen frei."""
    rclpy.init(args=args)
    node = Px4Adapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
