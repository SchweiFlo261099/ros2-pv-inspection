"""Start the sensor bridge, temperature conversion and static camera and LiDAR transforms."""

import os
from math import pi
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _static_tf(name, x, y, z, parent, child, rpy=None, quat=None):
    """Express one fixed sensor mount as a TF publisher using radians or a quaternion."""
    args = ['--x', str(x), '--y', str(y), '--z', str(z)]
    if quat is not None:
        args += ['--qx', str(quat[0]), '--qy', str(quat[1]), '--qz', str(quat[2]), '--qw', str(quat[3])]
    else:
        r, p, yaw = rpy or (0.0, 0.0, 0.0)
        args += ['--roll', str(r), '--pitch', str(p), '--yaw', str(yaw)]
    args += ['--frame-id', parent, '--child-frame-id', child]
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=name,
        arguments=args,
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )


def generate_launch_description():
    """Assemble the nodes and parameters evaluated by ros2 launch."""
    pkg_share = get_package_share_directory('pv_simulation')
    bridge_cfg = os.path.join(pkg_share, 'config', 'bridge.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # Optical-Frame-Rotation: +X rechts, +Y unten, +Z in Blickrichtung
    opt_quat = (-0.5, 0.5, -0.5, 0.5)

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('kelvin_resolution', default_value='0.01'),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='pv_gz_bridge',
            parameters=[{
                'config_file': bridge_cfg,
                'use_sim_time': use_sim_time,
            }],
            output='screen',
        ),

        Node(
            package='pv_simulation',
            executable='thermal_converter',
            name='pv_thermal_converter',
            parameters=[{
                'use_sim_time': use_sim_time,
                'kelvin_resolution': LaunchConfiguration('kelvin_resolution'),
            }],
            output='screen',
        ),

        # Sensormontage an base_link (Werte beim Anbau an die X500-SDF abgleichen)
        _static_tf('tf_rgb_mount', 0.05, 0.0, -0.05, 'base_link', 'rgb_camera_link', rpy=(0.0, 1.5707963, 0.0)),
        _static_tf('tf_rgb_optical', 0.0, 0.0, 0.0, 'rgb_camera_link', 'rgb_camera_optical_frame', quat=opt_quat),

        _static_tf('tf_thermal_mount', 0.05, 0.04, -0.05, 'base_link', 'thermal_camera_link', rpy=(0.0, 1.5707963, 0.0)),
        _static_tf('tf_thermal_optical', 0.0, 0.0, 0.0, 'thermal_camera_link', 'thermal_camera_optical_frame', quat=opt_quat),

        # Match the lidar_link pose in models/x500_pv/model.sdf.
        _static_tf(
            'tf_lidar_mount', 0.0, 0.0, -0.10, 'base_link', 'lidar_link', rpy=(pi, 0.0, pi)
        ),
        _static_tf(
            'tf_lidar_down_mount', -0.06, 0.0, -0.08,
            'base_link', 'lidar_down_link', rpy=(0.0, pi / 2.0, 0.0),
        ),
        _static_tf(
            'tf_lidar_up_mount', 0.0, 0.0, 0.50,
            'base_link', 'lidar_up_link', rpy=(0.0, -pi / 2.0, 0.0),
        ),
    ])
