#!/usr/bin/env python3
"""Integrationstest fuer pv_simulation: Topics, Hz, Frames, QoS, TF und Thermal-Werte."""

import sys
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from tf2_msgs.msg import TFMessage


EXPECTED_TFS = {
    ('base_link', 'rgb_camera_link'),
    ('rgb_camera_link', 'rgb_camera_optical_frame'),
    ('base_link', 'thermal_camera_link'),
    ('thermal_camera_link', 'thermal_camera_optical_frame'),
    ('base_link', 'lidar_link'),
    ('base_link', 'lidar_down_link'),
    ('base_link', 'lidar_up_link'),
}

SENSOR_SPECS = {
    '/pv/camera/rgb/image_raw': {'min_hz': 4.0, 'frame': 'rgb_camera_optical_frame'},
    '/pv/camera/rgb/camera_info': {'min_hz': 4.0, 'frame': 'rgb_camera_optical_frame'},
    '/pv/camera/thermal/image_raw': {'min_hz': 2.0, 'frame': 'thermal_camera_optical_frame'},
    '/pv/camera/thermal/camera_info': {'min_hz': 2.0, 'frame': 'thermal_camera_optical_frame'},
    '/pv/lidar/points': {'min_hz': 4.0, 'frame': 'lidar_link'},
    '/pv/lidar/down/points': {'min_hz': 4.0, 'frame': 'lidar_down_link'},
    '/pv/lidar/up/points': {'min_hz': 4.0, 'frame': 'lidar_up_link'},
}


class IntegrationVerifier(Node):
    """Collect live sensor samples and verify the ROS side of the Gazebo integration."""
    def __init__(self) -> None:
        super().__init__('pv_integration_verifier')

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        tf_static_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        diag_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.stats = {
            t: {'times': [], 'frame': None, 'stamp_sec': None}
            for t in ['/clock', *SENSOR_SPECS.keys()]
        }
        self.rgb_encoding = None
        self.thermal_stats = None
        self.lidar_points = {t: 0 for t in SENSOR_SPECS if t.startswith('/pv/lidar/')}
        self.seen_tfs = set()
        self.diag_ok = False
        self.diag_msg = 'Keine /diagnostics empfangen'

        self.create_subscription(Clock, '/clock', self._on_clock, sensor_qos)
        self.create_subscription(Image, '/pv/camera/rgb/image_raw', self._on_rgb, sensor_qos)
        self.create_subscription(
            CameraInfo, '/pv/camera/rgb/camera_info',
            lambda m: self._record('/pv/camera/rgb/camera_info', m.header), sensor_qos
        )
        self.create_subscription(Image, '/pv/camera/thermal/image_raw', self._on_thermal, sensor_qos)
        self.create_subscription(
            CameraInfo, '/pv/camera/thermal/camera_info',
            lambda m: self._record('/pv/camera/thermal/camera_info', m.header), sensor_qos
        )
        for topic in self.lidar_points:
            self.create_subscription(
                PointCloud2, topic, lambda msg, t=topic: self._on_lidar(msg, t), sensor_qos
            )
        self.create_subscription(TFMessage, '/tf_static', self._on_tf_static, tf_static_qos)
        self.create_subscription(DiagnosticArray, '/diagnostics', self._on_diag, diag_qos)

    def _record(self, topic: str, header) -> None:
        """Keep timing information for each incoming sensor stream."""
        entry = self.stats[topic]
        entry['times'].append(time.monotonic())
        entry['frame'] = header.frame_id
        entry['stamp_sec'] = header.stamp.sec + header.stamp.nanosec * 1e-9

    def _on_clock(self, msg: Clock) -> None:
        """Track simulation time separately from wall time."""
        entry = self.stats['/clock']
        entry['times'].append(time.monotonic())
        entry['stamp_sec'] = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_rgb(self, msg: Image) -> None:
        """Record the RGB stream and its advertised encoding."""
        self._record('/pv/camera/rgb/image_raw', msg.header)
        self.rgb_encoding = msg.encoding

    def _on_thermal(self, msg: Image) -> None:
        """Check the thermal image encoding and inspect numeric samples."""
        self._record('/pv/camera/thermal/image_raw', msg.header)
        if msg.encoding == '32FC1':
            arr = np.frombuffer(msg.data, dtype='<f4').reshape(msg.height, msg.width)
            valid = arr[np.isfinite(arr)]
            self.thermal_stats = {
                'encoding': msg.encoding,
                'min_c': float(valid.min()) if valid.size else float('nan'),
                'median_c': float(np.median(valid)) if valid.size else float('nan'),
                'max_c': float(valid.max()) if valid.size else float('nan'),
                'nan_count': int(np.isnan(arr).sum()),
                'valid_count': int(valid.size),
            }
        else:
            self.thermal_stats = {'encoding': msg.encoding, 'valid_count': 0}

    def _on_lidar(self, msg: PointCloud2, topic: str) -> None:
        """Associate the measured point cloud layout with its sensor topic."""
        self._record(topic, msg.header)
        self.lidar_points[topic] = msg.width * msg.height

    def _on_tf_static(self, msg: TFMessage) -> None:
        """Collect parent and child frame pairs for the required sensor mounts."""
        for tf in msg.transforms:
            self.seen_tfs.add((tf.header.frame_id, tf.child_frame_id))

    def _on_diag(self, msg: DiagnosticArray) -> None:
        """Retain status information for the final integration check."""
        for st in msg.status:
            if st.name == 'simulation_integration/thermal_converter':
                self.diag_ok = (st.level == DiagnosticStatus.OK)
                self.diag_msg = st.message

    def _calc_hz(self, times) -> float:
        """Estimate the mean rate from the intervals between samples."""
        if len(times) < 2:
            return 0.0
        dt = times[-1] - times[0]
        return (len(times) - 1) / dt if dt > 0 else 0.0

    def _has_best_effort_pub(self, topic: str) -> bool:
        """Check that the sensor publisher advertises the expected reliability policy."""
        infos = self.get_publishers_info_by_topic(topic)
        return any(i.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT for i in infos)

    def evaluate(self) -> int:
        """Summarise the observed streams and return a process status for automated checks."""
        failures = []
        print('\n=== Integrationstest pv_simulation ===\n')

        # 1. /clock
        clk = self.stats['/clock']
        clk_ok = len(clk['times']) >= 2 and (clk['stamp_sec'] or 0.0) > 0.0
        print(f"[{'PASS' if clk_ok else 'FAIL'}] /clock: {len(clk['times'])} msgs, sim_time={clk['stamp_sec']}")
        if not clk_ok:
            failures.append('/clock sendet keine Simulationszeit')

        # 2. Sensor-Topics (Frequenz, Frame-ID, QoS, Sim-Zeitstempel)
        for topic, spec in SENSOR_SPECS.items():
            entry = self.stats[topic]
            hz = self._calc_hz(entry['times'])
            qos_ok = self._has_best_effort_pub(topic)
            frame_ok = (entry['frame'] == spec['frame'])
            stamp = entry['stamp_sec']
            # Sim-Zeitstempel ist > 0 und kein Unix-Epoch (> 1e9)
            stamp_ok = stamp is not None and 0.0 < stamp < 1e9
            hz_ok = hz >= spec['min_hz']

            ok = hz_ok and qos_ok and frame_ok and stamp_ok
            print(
                f"[{'PASS' if ok else 'FAIL'}] {topic}\n"
                f"       Hz={hz:.1f} (min {spec['min_hz']}) | Frame={entry['frame']} "
                f"| BEST_EFFORT={qos_ok} | SimStamp={stamp}"
            )
            if not ok:
                failures.append(f'{topic} (hz={hz:.1f}, frame={entry["frame"]}, qos={qos_ok}, stamp={stamp})')

        # 3. RGB-Encoding & LiDAR-Punkte
        rgb_ok = self.rgb_encoding in ('rgb8', 'bgr8')
        print(f"[{'PASS' if rgb_ok else 'FAIL'}] RGB Encoding: {self.rgb_encoding}")
        if not rgb_ok:
            failures.append(f'RGB-Encoding unerwartet: {self.rgb_encoding}')

        for topic, points in self.lidar_points.items():
            print(f"[{'PASS' if points else 'FAIL'}] {topic} Punkte pro Scan: {points}")
            if not points:
                failures.append(f'{topic}: LiDAR-Punktwolke ist leer')

        # 4. Thermal-Werte in Celsius
        th = self.thermal_stats
        th_ok = (
            th is not None
            and th.get('encoding') == '32FC1'
            and th.get('valid_count', 0) > 0
            and -40.0 <= th['min_c'] <= 200.0
            and -40.0 <= th['max_c'] <= 200.0
        )
        if th and th.get('valid_count', 0) > 0:
            print(
                f"[{'PASS' if th_ok else 'FAIL'}] Thermal (32FC1, C): "
                f"Min={th['min_c']:.2f} C | Median={th['median_c']:.2f} C | "
                f"Max={th['max_c']:.2f} C | NaN={th['nan_count']}"
            )
        else:
            print(f"[FAIL] Thermal (32FC1, C): keine gueltigen Pixel ({th})")
        if not th_ok:
            failures.append('Thermal-Daten nicht gueltig oder nicht in 32FC1')

        # 5. /tf_static
        missing_tf = EXPECTED_TFS - self.seen_tfs
        tf_ok = len(missing_tf) == 0
        print(f"[{'PASS' if tf_ok else 'FAIL'}] /tf_static: {len(EXPECTED_TFS & self.seen_tfs)}/{len(EXPECTED_TFS)} Frames vorhanden")
        if not tf_ok:
            print(f"       Fehlend: {missing_tf}")
            failures.append(f'Fehlende TF-Frames: {missing_tf}')

        # 6. /diagnostics
        print(f"[{'PASS' if self.diag_ok else 'FAIL'}] /diagnostics: {self.diag_msg}")
        if not self.diag_ok:
            failures.append(f'/diagnostics nicht OK: {self.diag_msg}')

        print('\n--------------------------------------')
        if not failures:
            print('ERGEBNIS: ALLE TESTS BESTANDEN')
            return 0
        print(f'ERGEBNIS: {len(failures)} FEHLER')
        for f in failures:
            print(f'  - {f}')
        return 1


def main() -> None:
    """Observe the live ROS graph for the requested interval and report failures."""
    rclpy.init()
    node = IntegrationVerifier()
    deadline = time.monotonic() + 6.0
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    code = node.evaluate()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
