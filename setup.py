from glob import glob

from setuptools import find_packages, setup

package_name = 'ros2_waypoint_map_editor'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name,
            ['package.xml', 'README.md', 'README.ko.md', 'LICENSE']),
        ('share/' + package_name + '/examples',
            ['examples/example_waypoints.yaml']),
        ('share/' + package_name + '/maps', glob('maps/*')),
    ],
    install_requires=['Pillow', 'PyYAML', 'setuptools'],
    zip_safe=True,
    maintainer='moonshot',
    maintainer_email='ky942400@gmail.com',
    description='ROS2 occupancy-map waypoint editor with station workflows.',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'waypoint_editor = ros2_waypoint_map_editor.main:main',
            'ros2_waypoint_map_editor = ros2_waypoint_map_editor.main:main',
        ],
    },
)
