"""Translate Gazebo temperature samples into a ROS floating-point image in degrees Celsius."""

import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from sensor_msgs.msg import Image


class ThermalConverterNode(Node):
    """Preserve image timing while translating the sensor encoding and reporting stale data."""
    def __init__(self) -> None:
        super().__init__('pv_thermal_converter')

        self.declare_parameter('input_topic', '/pv/camera/thermal/image_raw_gz')
        self.declare_parameter('output_topic', '/pv/camera/thermal/image_raw')
        self.declare_parameter('output_frame_id', 'thermal_camera_optical_frame')
        self.declare_parameter('kelvin_resolution', 0.01)
        self.declare_parameter('min_valid_temp_c', -40.0)
        self.declare_parameter('max_valid_temp_c', 200.0)
        self.declare_parameter('max_sensor_age_s', 1.0)

        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        self.output_frame_id = self.get_parameter('output_frame_id').value
        self.kelvin_resolution = float(self.get_parameter('kelvin_resolution').value)
        self.min_valid_temp_c = float(self.get_parameter('min_valid_temp_c').value)
        self.max_valid_temp_c = float(self.get_parameter('max_valid_temp_c').value)
        self.max_sensor_age_s = float(self.get_parameter('max_sensor_age_s').value)

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        diag_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.sub = self.create_subscription(Image, input_topic, self._on_image, sensor_qos)
        self.pub = self.create_publisher(Image, output_topic, sensor_qos)
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', diag_qos)

        self._last_rx_monotonic = None
        self._last_image_stamp = None
        self._frame_count = 0
        self._last_error = ''

        self.create_timer(1.0, self._publish_diagnostics)
        self.get_logger().info(f'Thermal-Konverter aktiv: {input_topic} -> {output_topic} (32FC1, C)')

    def _on_image(self, msg: Image) -> None:
        """Decode the source byte order and reject out-of-range temperatures before publication."""
        endian = '>' if msg.is_bigendian else '<'
        try:
            if msg.encoding in ('mono16', '16UC1'):
                raw = np.frombuffer(msg.data, dtype=np.dtype(endian + 'u2')).reshape(msg.height, msg.width)
                temp_c = raw.astype(np.float32) * self.kelvin_resolution - 273.15
                invalid = (raw == 0) | (raw == 65535)
            elif msg.encoding == '32FC1':
                raw = np.frombuffer(msg.data, dtype=np.dtype(endian + 'f4')).reshape(msg.height, msg.width)
                temp_c = raw.astype(np.float32, copy=True) - 273.15
                invalid = ~np.isfinite(temp_c)
            else:
                self._last_error = f'Nicht unterstuetztes Encoding: {msg.encoding}'
                self.get_logger().error(self._last_error, throttle_duration_sec=5.0)
                return
        except ValueError as exc:
            self._last_error = f'Puffergroesse fehlerhaft: {exc}'
            return

        invalid |= (temp_c < self.min_valid_temp_c) | (temp_c > self.max_valid_temp_c)
        temp_c[invalid] = np.nan

        out = Image()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.output_frame_id
        out.height = msg.height
        out.width = msg.width
        out.encoding = '32FC1'
        out.is_bigendian = 0
        out.step = msg.width * 4
        out.data = temp_c.astype('<f4', copy=False).tobytes()

        self.pub.publish(out)
        self._last_rx_monotonic = time.monotonic()
        self._last_image_stamp = msg.header.stamp
        self._frame_count += 1
        self._last_error = ''

    def _publish_diagnostics(self) -> None:
        """Distinguish conversion failures from delayed delivery and old simulation timestamps."""
        status = DiagnosticStatus()
        status.name = 'simulation_integration/thermal_converter'
        status.hardware_id = 'gz_thermal_camera'

        if self._last_error:
            status.level = DiagnosticStatus.ERROR
            status.message = self._last_error
        elif self._last_rx_monotonic is None:
            status.level = DiagnosticStatus.WARN
            status.message = 'Warte auf erstes Thermalbild von Gazebo'
        else:
            rx_gap_s = time.monotonic() - self._last_rx_monotonic
            ros_age_s = (self.get_clock().now() - Time.from_msg(self._last_image_stamp)).nanoseconds * 1e-9
            status.values.append(KeyValue(key='rx_gap_monotonic_s', value=f'{rx_gap_s:.3f}'))
            status.values.append(KeyValue(key='ros_data_age_s', value=f'{ros_age_s:.3f}'))
            if rx_gap_s > self.max_sensor_age_s or ros_age_s > self.max_sensor_age_s:
                status.level = DiagnosticStatus.ERROR
                status.message = 'Thermal-Datenstrom veraltet oder unterbrochen'
            else:
                status.level = DiagnosticStatus.OK
                status.message = 'Thermal-Datenstrom aktiv'

        status.values.append(KeyValue(key='frames_converted', value=str(self._frame_count)))
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status.append(status)
        self.diag_pub.publish(arr)


def main(args=None) -> None:
    """Spin the converter until shutdown and release its ROS handles."""
    rclpy.init(args=args)
    node = ThermalConverterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
