"""Start the PV perception node (module detection, 3D localization, module map, freeze, thermal)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Assemble the nodes and parameters evaluated by ros2 launch."""
    def arg(name):
        """Expose a launch parameter while keeping its default in one place."""
        return LaunchConfiguration(name)

    default_params = os.path.join(
        get_package_share_directory('pv_perception'), 'config', 'perception.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='YAML file with all perception parameters.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use the Gazebo clock (/clock). Must be true in the simulation.'),
        DeclareLaunchArgument(
            'test_fake_modules', default_value='false',
            description='TEST ONLY: put the 16 known house_01 modules into the map.'),
        DeclareLaunchArgument(
            'test_thermal', default_value='false',
            description='TEST ONLY: freeze the test modules at mission start and '
                        'evaluate thermal images already in phase SURVEY.'),
        DeclareLaunchArgument(
            'test_drone_start_x', default_value='0.0',
            description='TEST ONLY: drone start position in the Gazebo world (x).'),
        DeclareLaunchArgument(
            'test_drone_start_y', default_value='0.0',
            description='TEST ONLY: drone start position in the Gazebo world (y).'),
        DeclareLaunchArgument(
            'test_drone_start_z', default_value='0.0',
            description='TEST ONLY: drone start position in the Gazebo world (z).'),

        Node(
            package='pv_perception',
            executable='module_detector_node',
            name='pv_perception',
            output='screen',
            parameters=[
                arg('params_file'),          # all tuned values
                {                            # launch arguments win over the file
                    'use_sim_time': arg('use_sim_time'),
                    'test_fake_modules': arg('test_fake_modules'),
                    'test_thermal': arg('test_thermal'),
                    'test_drone_start_x': arg('test_drone_start_x'),
                    'test_drone_start_y': arg('test_drone_start_y'),
                    'test_drone_start_z': arg('test_drone_start_z'),
                },
            ],
        ),
    ])
