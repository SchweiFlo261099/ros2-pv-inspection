"""Register the ROS package in the ament index and install its Python entry points."""

from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'pv_simulation'


def collect_tree(root_dir):
    """Preserve nested model and mesh paths in the installed Gazebo share directory."""
    entries = []
    if not os.path.isdir(root_dir):
        return entries
    for dirpath, _, filenames in os.walk(root_dir):
        if filenames:
            files = [os.path.join(dirpath, f) for f in filenames]
            entries.append((os.path.join('share', package_name, dirpath), files))
    return entries


data_files = [
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
]
data_files += collect_tree('models')
data_files += collect_tree('worlds')

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files,
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Paul Purkart',
    maintainer_email='SchweiFlo261099@users.noreply.github.com',
    description='Gazebo-Bridges, statische TF und Thermal-Konverter fuer die PV-Drohneninspektion.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'thermal_converter = pv_simulation.thermal_converter_node:main',
        ],
    },
)
