import os
from glob import glob
from setuptools import setup

package_name = 'uarc_hardware'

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
    description='UARC hardware abstraction layer: vehicle adapter base class and capability model.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
    ]},
)
