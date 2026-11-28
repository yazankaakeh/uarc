import os
from glob import glob
from setuptools import setup

package_name = 'uarc_core'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yazan Kaaka',
    maintainer_email='yazan@example.com',
    description='UARC core: platform-agnostic mission state machine and mission manager node.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'mission_manager = uarc_core.mission_manager:main',
        'mode_manager = uarc_core.mode_manager:main',
            'value_mission = uarc_core.value_mission:main',
        'keyboard_teleop = uarc_core.keyboard_teleop:main',
        'joy_teleop = uarc_core.joy_teleop:main',
    ]},
)
