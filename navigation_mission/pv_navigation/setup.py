"""Register the ROS package in the ament index and install its Python entry points."""

from setuptools import find_packages, setup

package_name = 'pv_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ROS 2 PV Inspection',
    maintainer_email='SchweiFlo261099@users.noreply.github.com',
    description='GNSS survey planning, PX4 telemetry and simulated PV inspection missions.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'px4_adapter = pv_navigation.px4_adapter:main',
            'survey_area = pv_navigation.survey_area:main',
        ],
    },
)
