import os
from glob import glob
from setuptools import setup

package_name = 'uarc_simulation'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'models/uarc_rover'), glob('models/uarc_rover/*')),
        (os.path.join('share', package_name, 'models/uarc_rover_360'), glob('models/uarc_rover_360/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yazan Kaaka',
    maintainer_email='yazan@example.com',
    description='UARC Gazebo Harmonic worlds, rover model and ros_gz bridge configs.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
    ]},
)
