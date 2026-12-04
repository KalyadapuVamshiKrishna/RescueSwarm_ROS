from setuptools import setup
import os
from glob import glob

package_name = 'drone_navigation'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='drone_dev',
    maintainer_email='drone@ros2.dev',
    description='Drone autonomous navigation state machine',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'navigation_node = drone_navigation.navigation_node:main',
        ],
    },
)
