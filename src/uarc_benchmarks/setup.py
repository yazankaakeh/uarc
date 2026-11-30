import os
from glob import glob
from setuptools import setup

package_name = 'uarc_benchmarks'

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
    description='UARC research measurement tools (latency, resources, RTF, task metrics) exporting CSV.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'latency_probe = uarc_benchmarks.latency_probe:main',
        'resource_monitor = uarc_benchmarks.resource_monitor:main',
        'command_latency = uarc_benchmarks.command_latency:main',
        'perception_latency = uarc_benchmarks.perception_latency:main',
        'mission_logger = uarc_benchmarks.mission_logger:main',
        'net_emulator = uarc_benchmarks.net_emulator:main',
        'control_latency = uarc_benchmarks.control_latency:main',
        'detection_accuracy = uarc_benchmarks.detection_accuracy:main',
        'dataset_collector = uarc_benchmarks.dataset_collector:main',
        'localization_error = uarc_benchmarks.localization_error:main',
        'scene_eval = uarc_benchmarks.scene_eval:main',
        'aerial_dataset = uarc_benchmarks.aerial_dataset:main',
        'gz_truth = uarc_benchmarks.gz_truth:main',
    ]},
)
